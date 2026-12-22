# Copyright 2026 Yue Zhang
# SPDX-License-Identifier: Apache-2.0
"""
Turn the eaves found in flight into photo viewpoints and a way round the house.

plan_inspection(): one viewpoint per gutter segment, facing it, chosen and
joined by the path planner (pathplan.py) on the height map of everything
seen. Geometry only; the plan still goes through check_plan().
把飞行中识别出的屋檐变成逐段拍照的视点和绕行航线：纯几何，仍然要通过 check_plan()。
"""

from dataclasses import dataclass
import math
from typing import Callable, Dict, List, Optional, Sequence, Tuple, TYPE_CHECKING

from wukong_flight.skills import GoTo, HeightField, Limits, Skill, TakePhoto
from wukong_perception.geometry import Eave, segment_eave, segments_for

if TYPE_CHECKING:
    import numpy as np
    from wukong_perception.heightmap import HeightMap

    from .pathplan import AboveConfig, PointSight, ViewConfig

Point = Tuple[float, float]


@dataclass(frozen=True)
class InspectionConfig:
    segment_length: float = 3.0    # m, longest gutter segment per photo
    # Photograph this far past each measured end of an eave: measured eaves stop
    # a little short at gable ends, and gutter ends (by the downspouts) are where
    # debris collects. 每条屋檐两端多拍这么远：测得的屋檐在山墙端会短一点，
    # 而水槽两端（落水管旁）正是最容易积杂物的地方。
    end_margin: float = 0.3
    # ...and this far where the eave runs into a taller part of the building (a
    # garage roof against the house wall). There, scans that do not line up
    # spread the taller wall over the lower roof and the measured eave stops
    # short by about their misalignment (under 0.1 m without drift, 1.0-1.2 m
    # in Gazebo). Past the real end the photo only shows the wall.
    # 屋檐一端紧挨更高的楼体（车库屋面接主楼墙）时多拍这么远：扫描没对齐时，高墙在高度图
    # 里会盖到低屋面上，测得的屋檐比实际短，短多少取决于没对齐的程度（无漂移时不到 0.1 米，
    # Gazebo 中 1.0 到 1.2 米）。拍过头的部分只是墙。
    wall_margin: float = 1.2
    # ...and this far past the line of a higher eave, where the eave meets the
    # edge of a higher roof and its gutter runs on under that edge (under_line):
    # past the real end the photo shows that roof. That edge, as measured, is
    # spread out over the lower roof by 0.2 to 0.35 m in the owner's scene in
    # Gazebo (2026-12-13), and the lower eave stops 0.05 to 0.2 m short of it.
    # wall_margin there made an eave 1.3 m long 3.7 m with both ends under a
    # wing's edge: two segments, the first mostly past the real end, its middle
    # under a spruce's margin, photographed only from the side; 0.7 m past the
    # measured end fell 0.5 m short of the gutter's end once, where the eave
    # stopped 0.2 m short of the wing's line.
    under_margin: float = 0.7


@dataclass
class PhotoTarget:
    """What a planned photo is meant to show, for cropping and the report."""

    label: str
    gutter: str
    segment: int                   # 1-based
    segments: int
    start: Point
    end: Point
    height: float
    viewpoint: Tuple[float, float, float]
    # One home of a townhouse row (set by HouseTask): a point on this gutter's
    # line inside the home being inspected, and the part of the segment known
    # to be that home's without looking (it may run past a party wall, so the
    # boundary shows in the photo). None: the whole segment is the house's.
    # 联排中的一户：本水槽线上位于目标户内的一点，以及不看照片就能确定属于目标户的那部分
    # （段可能越过共用墙，好让分界出现在照片里）。None 表示整段都属于这栋房子。
    home: Optional[Point] = None
    claim: Optional[Tuple[Point, Point]] = None
    # Whether a party wall bounds the home toward this segment's start and
    # toward its end: an end unit has none toward the row's end, where a
    # corner can look like a boundary. 目标户在本段起点方向和终点方向是否有共用墙：
    # 端户朝整排尽头的方向没有，那里的转角可能被看成分界。
    walls: Tuple[bool, bool] = (True, True)
    # The gimbal camera's pitch for a photo from above (degrees, negative down);
    # None for a level photo with the forward camera. 从上方拍照时云台的俯仰角；
    # 水平拍照（前视相机）时为 None。
    gimbal_pitch: Optional[float] = None


# The gutter name of the pieces of eave not measured, reported not inspected
# (HouseTask._eave_pieces).
EAVE_PIECES = 'eave pieces'
OUTLINE_STRETCHES = 'outline stretches'    # the marked outline's, with no eave measured
ROOF_NOT_SEEN = 'roof not seen'            # inside the marked outline, by no scan
# The gutter name for all of the home's gutters, when the flight ended before any was
# planned a photo: reported not inspected (run_task).
WHOLE_HOME = 'the whole home'


@dataclass
class Skipped:
    """A gutter segment that will not be photographed, and why."""

    label: str
    gutter: str
    segment: int                   # 1-based; 0 for the way home
    start: Point
    end: Point
    reason: str
    segments: int = 0              # of the eave's segments
    # The eave's height, as PhotoTarget's: which gutter it is where two share a
    # line seen from above (a garage's against the house's wall).
    height: Optional[float] = None
    # For a stretch of the roof's lower edge not measured as an eave
    # (heightmap.eave_pieces): its cells, (north, east), which need not lie on a
    # line (a corner's three sides). start and end are its ends along the way it
    # runs most.
    points: Optional[List[Point]] = None
    # How wide each of those cells is where not the height map's: a piece of roof
    # not seen is told on a coarser grid.
    cell: Optional[float] = None


def _extended(e: Eave, before: float, after: float) -> Eave:
    """Return the eave lengthened by `before` at its start and `after` at its end."""
    if (before <= 0 and after <= 0) or e.length < 1e-6:
        return e
    dn = (e.end[0] - e.start[0]) / e.length
    de = (e.end[1] - e.start[1]) / e.length
    return Eave(e.name, (round(e.start[0] - dn * before, 3), round(e.start[1] - de * before, 3)),
                (round(e.end[0] + dn * after, 3), round(e.end[1] + de * after, 3)),
                e.height, e.side_bearing_deg)


def runs_into_taller(e: Eave, at_end: bool, surfaces: Sequence[HeightField],
                     reach: float = 1.5, inside: float = 0.3, rise: float = 1.5) -> bool:
    """
    Whether something much taller stands just past one end of the eave, on its roof side.

    That is a lower roof meeting a taller part of the building, where the
    gutter runs on up to the wall. Looked for within `reach` past the end,
    `inside` back from the eave line, at least `rise` above the eave: a roof
    of its own rises less than that so close to its edge.
    屋檐一端外侧（屋面一侧）紧挨着高得多的东西：低屋面接更高的楼体，水槽一直通到墙边。
    在端点外 reach 以内、屋檐线往里 inside 处找，比屋檐高 rise 以上才算；
    自身的屋面离边缘这么近时升不了这么高。
    """
    if e.length < 1e-6:
        return False
    sign = 1.0 if at_end else -1.0
    dn = sign * (e.end[0] - e.start[0]) / e.length
    de = sign * (e.end[1] - e.start[1]) / e.length
    p0 = e.end if at_end else e.start
    o = e.outward
    steps = max(1, int(round(reach / 0.1)))
    for k in range(1, steps + 1):
        t = k * reach / steps
        n = p0[0] + dn * t - o[0] * inside
        east = p0[1] + de * t - o[1] * inside
        for hf in surfaces:
            h = hf.height_at(n, east)
            if h is not None and h > e.height + rise:
                return True
    return False


def under_line(e: Eave, at_end: bool, eaves: Sequence[Eave], over: float = 0.1,
               reach: float = 1.0, back: float = 0.3, beyond: float = 0.6) -> Optional[float]:
    """
    How far past one end of the eave the line of a higher eave crosses it; None if none does.

    That is a lower roof meeting the edge of a higher one: its gutter runs on
    under the higher roof's edge, and in the height map that edge, spread by
    scans that do not line up, covers the lower roof's end, so the measured
    eave stops short of the corner, as at a taller wall (runs_into_taller).
    Another of `eaves` at least `over` higher, turned 60 to 120 degrees and
    facing back towards this end (its roof lies past the end, over the line;
    at an outside corner the other eave faces away), whose line crosses this
    one's from `back` before the end (negative) to `reach` past it, within
    `beyond` of that eave's own ends; the nearest such crossing. In the
    owner's scene in Gazebo (2026-12-12) the cross gable's eave in the front
    gap, 0.2 m below the wings', was measured 0.15 to 0.45 m short of the
    wing's eave line in four flights; two piles of leaves lay there, partly
    under the wing's edge, and the photo, 0.3 m past the end, showed less
    than half of either.
    """
    if e.length < 1e-6:
        return None
    sign = 1.0 if at_end else -1.0
    dn = sign * (e.end[0] - e.start[0]) / e.length
    de = sign * (e.end[1] - e.start[1]) / e.length
    a = e.end if at_end else e.start
    found: Optional[float] = None
    for f in eaves:
        if f is e or f.length < 1e-6 or f.height < e.height + over:
            continue
        turn = abs((f.side_bearing_deg - e.side_bearing_deg + 180) % 360 - 180)
        if not 60 <= turn <= 120 or f.outward[0] * dn + f.outward[1] * de >= 0:
            continue
        fn = (f.end[0] - f.start[0]) / f.length
        fe = (f.end[1] - f.start[1]) / f.length
        den = fn * de - dn * fe
        if abs(den) < 1e-9:
            continue
        # a + t (dn, de) = f.start + s (fn, fe)
        qn, qe = f.start[0] - a[0], f.start[1] - a[1]
        t = (fn * qe - fe * qn) / den
        s = (dn * qe - de * qn) / den
        if -back <= t <= reach and -beyond <= s <= f.length + beyond:
            found = t if found is None else min(found, t)
    return found


# Shorter runs past an eave's end are not taken for the roof going on: a measured
# end is within about half a metre of where the edge stops being seen (_extend).
RUN_ON_MIN = 1.0


def lengthened(hm: 'HeightMap', eaves: Sequence[Eave], apart: Optional['np.ndarray'] = None,
               min_length: float = RUN_ON_MIN, height_tol: float = 0.4, reach: float = 1.5,
               offset: float = 0.7, over: Optional['np.ndarray'] = None,
               within: Optional[Callable[['np.ndarray'], bool]] = None,
               house: Optional['np.ndarray'] = None, house_in: float = 0.0,
               farthest: float = 10.0,
               free: Optional[Callable[['np.ndarray'], 'np.ndarray']] = None) -> List[Eave]:
    """
    Return the eaves carried on past their measured ends as far as the roof runs on.

    heightmap.runs_on, from each end: where the roof goes on at the eave's
    height, or is not seen between pieces of it, the gutter may go on, though
    its edge was not measured there. A run of min_length or more is added to
    the eave, so that plan_inspection photographs it as it does the rest, or
    sets it aside segment by segment, with the reason. A run stops at another
    of the eaves at about the same height (height_tol): where that one's line
    crosses it, within reach of that eave (a corner, the eave round it measured
    up to it), or at that one's near end if it runs along the same line, within
    offset of it (another piece of the same eave). Where that line crosses it up
    to reach behind the end, the eave has reached its corner, and runs on no
    further: offline, tree_corner's west eave, measured to its corner, ran on
    2.4 m past it under the spruce. apart: cells of other buildings; over: the
    heights of what is not of the building, under which the gutter may run on
    hidden, within `within`; house: how high the site prior has the house, along
    which the roof not seen may go on, the prior within house_in of where it lies
    (runs_on). It looks up to farthest past each end. free: whether the air at
    given points was seen free; where it was, on an eave's line at its height, no
    roof is there and the run stops (runs_on).
    """
    from wukong_perception.heightmap import runs_on
    out = []
    for e in eaves:
        if e.length < 1e-6:
            out.append(e)
            continue
        runs = []
        for at_end in (False, True):
            run = runs_on(hm, e, at_end, reach=farthest, apart=apart, over=over,
                          within=within, house=house, house_in=house_in, free=free)
            if run < min_length:
                runs.append(0.0)
                continue
            sign = 1.0 if at_end else -1.0
            dn = sign * (e.end[0] - e.start[0]) / e.length
            de = sign * (e.end[1] - e.start[1]) / e.length
            a = e.end if at_end else e.start
            for f in eaves:
                if f is e or f.length < 1e-6 or abs(f.height - e.height) > height_tol:
                    continue
                turn = abs((f.side_bearing_deg - e.side_bearing_deg + 180) % 360 - 180)
                fn = (f.end[0] - f.start[0]) / f.length
                fe = (f.end[1] - f.start[1]) / f.length
                qn, qe = f.start[0] - a[0], f.start[1] - a[1]
                if 60 <= turn <= 120:
                    # a + t (dn, de) = f.start + u (fn, fe)
                    den = fn * de - dn * fe
                    if abs(den) < 1e-9:
                        continue
                    t = (fn * qe - fe * qn) / den
                    u = (dn * qe - de * qn) / den
                    # At or just behind this end: the eave has reached its corner.
                    if -reach <= u <= f.length + reach and -reach < t < run:
                        run = max(t, 0.0)
                elif turn <= 20:
                    mid = f.point(0.5)
                    if abs((mid[0] - a[0]) * e.outward[0]
                           + (mid[1] - a[1]) * e.outward[1]) > offset:
                        continue
                    near = min((q[0] - a[0]) * dn + (q[1] - a[1]) * de
                               for q in (f.start, f.end))
                    if 0 < near < run:
                        run = near
            runs.append(round(run, 3))
        out.append(_extended(e, *runs))
    return out


def _around_blocked(length: float, ok: Callable[[float], bool], segment_length: float,
                    step: float = 0.25) -> Optional[List[Tuple[float, float]]]:
    """
    Split an eave into parts around where it cannot be photographed: [(from, to), ...] in m.

    ok(x): a segment whose middle is x m along the eave can be photographed,
    sampled every `step`. Each stretch of ok middles is covered by parts no
    longer than segment_length with their middles in it; the part next to a
    stretch that is not ok is as long as it may be, its middle the last ok one,
    so it reaches as far into that stretch as a photo can (tree_corner offline:
    the spruce's margin closes the first 6.2 m of the 11 m west gutter to
    viewpoints from above; the photos start 4.75 m along it, not 5.5 m as with
    equal parts).
    What no part reaches is left in parts of its own, for the caller to skip or
    photograph some other way. None where every middle sampled is ok, or none
    (an end of the eave alone is the middle of no part).
    """
    k = max(1, int(math.ceil(length / step - 1e-6)))
    xs = [length * j / k for j in range(k + 1)]
    good = [ok(x) for x in xs]
    if all(good) or not any(good):
        return None
    half = segment_length / 2

    def centred(x: float) -> Tuple[float, float]:
        w = min(half, x, length - x)
        return (x - w, x + w)

    covered: List[Tuple[float, float]] = []
    j = 0
    while j <= k:
        if not good[j]:
            j += 1
            continue
        first = j
        while j < k and good[j + 1]:
            j += 1
        head = centred(xs[first]) if first > 0 else None
        tail = centred(xs[j]) if j < k else None
        r0 = head[1] if head else 0.0
        r1 = tail[0] if tail else length
        run = [head] if head else []
        if r1 - r0 > 1e-6:
            m = max(1, int(math.ceil((r1 - r0) / segment_length - 1e-6)))
            run += [(r0 + (r1 - r0) * i / m, r0 + (r1 - r0) * (i + 1) / m) for i in range(m)]
        if tail and tail != head:
            run.append(tail)
        # A part centred on the eave's very end has no length: there is none.
        covered += [p for p in run if p[1] - p[0] > 1e-6]
        j += 1
    if not covered:
        return None
    parts = list(covered)
    reach = 0.0
    for x0, x1 in sorted(covered) + [(length, length)]:
        if x0 - reach > 1e-3:
            m = max(1, int(math.ceil((x0 - reach) / segment_length - 1e-6)))
            parts += [(reach + (x0 - reach) * i / m, reach + (x0 - reach) * (i + 1) / m)
                      for i in range(m)]
        reach = max(reach, x1)
    return sorted(parts)


def _covered(spans: Sequence[Tuple[float, float]], seen: Sequence[bool]) -> float:
    """Return the length the spans that are `seen` cover together (where they overlap, once)."""
    total, reach = 0.0, -math.inf
    for x0, x1 in sorted(s for s, v in zip(spans, seen) if v):
        total += max(0.0, x1 - max(x0, reach))
        reach = max(reach, x1)
    return total


def _open(parts: Sequence[Tuple[Tuple[float, float], Optional[tuple]]]
          ) -> List[Tuple[float, float]]:
    """Return the stretches of an eave with nothing found, parts that touch as one."""
    out: List[Tuple[float, float]] = []
    for (x0, x1), f in sorted(parts, key=lambda part: part[0]):
        if f is not None:
            continue
        if out and x0 - out[-1][1] <= 1e-2:
            out[-1] = (out[-1][0], x1)
        else:
            out.append((x0, x1))
    return out


def _together(first: Sequence[Tuple[float, float]], first_found: Sequence[tuple],
              second: Sequence[Tuple[float, float]], second_found: Sequence[tuple],
              segment_length: float) -> List[Tuple[Tuple[float, float], Optional[tuple]]]:
    """
    Return two ways of dividing an eave put together: [((from, to), what was found or None)].

    Each way is its parts in m along the eave and, for each, (middle, viewpoint,
    pitch), the viewpoint None where it has none. The first way's parts with a
    viewpoint are kept; then the second's with one, where they lie in what those
    leave; what is left of the eave comes in parts no longer than segment_length,
    with None, to be set aside.
    """
    kept = [(x, f) for x, f in zip(first, first_found) if f[1] is not None]
    kept += [(x, f) for x, f in zip(second, second_found) if f[1] is not None
             and all(x[1] <= y[0] + 1e-3 or x[0] >= y[1] - 1e-3 for y, _ in kept)]
    kept.sort(key=lambda part: part[0])
    length = max(x1 for _, x1 in list(first) + list(second))
    out: List[Tuple[Tuple[float, float], Optional[tuple]]] = []
    reach = 0.0
    for (x0, x1), f in kept + [((length, length), None)]:
        if x0 - reach > 1e-3:
            m = max(1, int(math.ceil((x0 - reach) / segment_length - 1e-6)))
            out += [((reach + (x0 - reach) * i / m, reach + (x0 - reach) * (i + 1) / m), None)
                    for i in range(m)]
        if x1 - x0 > 1e-6:
            out.append(((x0, x1), f))
        reach = max(reach, x1)
    return out


def plan_inspection(eaves: Sequence[Eave], surfaces: Sequence[HeightField],
                    here: Tuple[float, float, float], home: Point, limits: Limits,
                    cfg: InspectionConfig = InspectionConfig(),
                    view: Optional['ViewConfig'] = None,
                    points: Optional['PointSight'] = None,
                    building: Optional[Sequence[HeightField]] = None,
                    seen_free: Optional[Callable[[Tuple[float, float, float]], bool]] = None,
                    others: Optional['np.ndarray'] = None, gimbal: bool = False,
                    above: Optional['AboveConfig'] = None,
                    trees: Optional['np.ndarray'] = None
                    ) -> Tuple[List[Skill], Dict[str, PhotoTarget], List[Skipped]]:
    """
    Photograph every segment of the given eaves, flying around whatever is there.

    surfaces: HeightFields of everything seen (for line of sight); limits must
    already contain them as no-fly zones. points, the points seen: where no
    viewpoint in front of a segment works, one further along is looked for
    (side_viewpoint), where seen_free says the space round it was seen free,
    its judged part showing nothing of others (points of the other buildings,
    pathplan.shows_others). trees: points of trees seen in flight, where they
    stand out in front of an eave added to points. building: the house alone,
    for where an eave runs into a taller part of it (default: surfaces); where it
    meets a higher one of
    `eaves`, under_margin past that eave's line (under_line). A segment
    that cannot be photographed is skipped, with the reason recorded. Ends at
    home's position at a safe altitude, so a following ReturnHome only has to
    land.

    gimbal: the vehicle has the gimbal camera (sensor class A+D). Each segment is
    then photographed from above first (the viewpoint ladder's level 0,
    pathplan.above_viewpoint), and from the side only where no viewpoint above
    works; where some of an eave's equal parts have none, its parts are laid
    out round the stretch without one (_around_blocked), and what then has none
    from above is photographed from beside it, as far as that shows
    (pathplan.beside_viewpoints), before the side views are asked.
    有云台相机时每段先尝试从上方拍（视点阶梯第 0 级），不行再从侧面拍。
    """
    from .pathplan import (above_viewpoint, AboveConfig, beside_viewpoints, choose_viewpoint,
                           Planner, points_shown, route_home, side_viewpoint, ViewConfig,
                           worth_it)
    above = above or AboveConfig()
    planner = Planner(limits, home=home)
    view = view or ViewConfig()
    building = surfaces if building is None else building
    skills: List[Skill] = []
    targets: Dict[str, PhotoTarget] = {}
    skipped: List[Skipped] = []

    sights: dict = {}

    def sight_of(e: Eave) -> Optional['PointSight']:
        """Return the points seen, and of the trees seen in flight what stands before e."""
        if points is None or trees is None or not len(trees):
            return points
        if e.name not in sights:
            out = ((trees[:, 0] - e.start[0]) * e.outward[0]
                   + (trees[:, 1] - e.start[1]) * e.outward[1])
            sights[e.name] = points.plus(trees[out > view.side_front])
        return sights[e.name]

    def view_of(e: Eave, a: Point, b: Point):
        """Return (point to face, viewpoint, gimbal pitch) for a..b; no viewpoint: None."""
        mid = ((a[0] + b[0]) / 2, (a[1] + b[1]) / 2)
        found = (above_viewpoint(planner, mid, e.height, e.outward, surfaces, above)
                 if gimbal else None)
        vp, pitch = found if found is not None else (None, None)
        if vp is None:
            # What stands against the gutter hides it too, seen on the points alone.
            sight = sight_of(e)
            vp = choose_viewpoint(planner, mid, e.height, e.outward, surfaces, view,
                                  None if sight is None else lambda p: worth_it(
                                      points_shown(p, a, b, e.height, sight, view), a, b, view))
        if vp is None and points is not None:
            vp = side_viewpoint(planner, a, b, e.height, e.outward, sight, view,
                                seen_free, others)
        return mid, vp, pitch

    # Viewpoints for every segment first. 先为每一段选好视点。
    plans = []
    for e in eaves:
        margins = []
        for at_end in (False, True):
            under = under_line(e, at_end, eaves) if cfg.under_margin > 0 else None
            if cfg.wall_margin > 0 and runs_into_taller(e, at_end, building):
                margins.append(max(cfg.end_margin, cfg.wall_margin))
            elif under is not None:
                margins.append(max(cfg.end_margin, under + cfg.under_margin))
            else:
                margins.append(cfg.end_margin)
        before, after = margins
        e = _extended(e, before, after)
        n = segments_for(e, cfg.segment_length)
        ends = segment_eave(e, n)
        found = [view_of(e, a, b) for a, b in ends]
        if gimbal and any(vp is None for _, vp, _ in found):
            # Equal parts with some that cannot be photographed (their middles
            # under a tree's margin): parts around where it cannot be instead,
            # where they photograph more of it (_around_blocked).
            def ok(x: float, e: Eave = e) -> bool:
                return above_viewpoint(planner, e.point(x / e.length), e.height, e.outward,
                                       surfaces, above) is not None
            spans = _around_blocked(e.length, ok, cfg.segment_length)
            if spans is not None:
                again = [(e.point(x0 / e.length), e.point(x1 / e.length)) for x0, x1 in spans]
                found_again = [view_of(e, a, b) for a, b in again]
                was = [(e.length * i / n, e.length * (i + 1) / n) for i in range(n)]
                equal = found
                best = _covered(was, [vp is not None for _, vp, _ in equal])
                if _covered(spans, [vp is not None for _, vp, _ in found_again]) > best + 0.1:
                    best = _covered(spans, [vp is not None for _, vp, _ in found_again])
                    ends, found = again, found_again
                # Or the parts around it that can be photographed, and in what they
                # leave, the equal parts that can (from the side): tree_corner offline
                # (2026-12-16), a west eave of 12.6 m with no viewpoint from above over
                # its first 6.7 m. Its equal parts had the second from the side and the
                # last two from above; the parts around had the last three from above
                # and none from the side. Either left 2.1 m or more of the gutter out
                # that the other photographed.
                both = _together(spans, found_again, was, equal, cfg.segment_length)
                if _covered([x for x, _ in both], [f is not None for _, f in both]) > best + 0.1:
                    ends = [(e.point(x0 / e.length), e.point(x1 / e.length))
                            for (x0, x1), _ in both]
                    found = [f if f is not None else view_of(e, a, b)[:1] + (None, None)
                             for (_, f), (a, b) in zip(both, ends)]
        if gimbal and any(pitch is None for _, _, pitch in found):
            parts = []
            for (a, b), f in zip(ends, found):
                x0, x1 = (math.dist(e.start, p) for p in (a, b))
                parts.append(((x0, x1), f if f[2] is not None else None))
            beside = beside_viewpoints(planner, e, _open(parts), surfaces, cfg.segment_length,
                                       above)
            if beside:
                parts = [p for p in parts if p[1] is not None]
                parts += [(x, (face, vp, pitch)) for x, vp, pitch, face in beside]
                rest = _together([x for x, _ in parts], [f for _, f in parts],
                                 [(0.0, e.length)], [(None, None, None)], cfg.segment_length)
                ends = [(e.point(x0 / e.length), e.point(x1 / e.length)) for (x0, x1), _ in rest]
                found = [f if f is not None else view_of(e, a, b)
                         for (_, f), (a, b) in zip(rest, ends)]
        n = len(ends)
        views = []
        for i, ((a, b), (mid, vp, pitch)) in enumerate(zip(ends, found), 1):
            label = f'{e.name} segment {i} of {n}'
            if vp is None:
                skipped.append(Skipped(label, e.name, i, a, b,
                                       'no safe viewpoint that can see it', n, e.height))
                continue
            views.append((label, i, n, a, b, mid, vp, pitch))
        if views:
            plans.append((e, views))

    pos = here
    while plans:
        # Nearest eave next, entered from its nearer end. 先去最近的屋檐，从较近的一端开始。
        best = min(range(len(plans)), key=lambda k: min(
            math.dist(pos, plans[k][1][0][6]), math.dist(pos, plans[k][1][-1][6])))
        e, views = plans.pop(best)
        if math.dist(pos, views[-1][6]) < math.dist(pos, views[0][6]):
            views = views[::-1]
        for label, i, n, a, b, mid, vp, pitch in views:
            route = planner.path(pos, vp)
            if route is None:
                skipped.append(Skipped(label, e.name, i, a, b, 'no safe path to its viewpoint',
                                       n, e.height))
                continue
            for p in route[:-1]:
                skills.append(GoTo(*p))
            skills.append(GoTo(*vp, look_at=(round(mid[0], 2), round(mid[1], 2))))
            skills.append(TakePhoto(label, gimbal_pitch=pitch))
            targets[label] = PhotoTarget(label, e.name, i, n, a, b, e.height, vp,
                                         gimbal_pitch=pitch)
            pos = vp
    # Back above home, at an altitude from which the way is clear. 回到起飞点上方。
    route = route_home(planner, pos, home)
    if route is None:
        skipped.append(Skipped('return', '', 0, home, home, 'no safe path home found'))
    else:
        skills += [GoTo(*p) for p in route]
    return skills, targets, skipped


def surfaces_from_heightmap(hm: 'HeightMap', res: float = 0.5, min_height: float = 0.8,
                            name: str = 'surroundings', keep: Optional['np.ndarray'] = None,
                            margin: Optional[float] = None) -> HeightField:
    """
    Convert a perception HeightMap (numpy) to a flight-layer HeightField no-fly zone.

    Cells are max-pooled to about `res` (a whole number of the map's cells, on
    the map's own origin, so each coarse cell covers exactly its fine cells).
    Only cells at least min_height above the ground are kept, and heights are
    put back into the altitude frame the vehicle flies in (ground_level added).
    keep, a boolean mask over the map, leaves out the cells it does not hold;
    margin is the zone's own (None: the limits' margin).
    把感知的高度图按最大值降采样为飞行层的高度场禁飞区，高度换回飞行使用的高度坐标系。
    """
    import numpy as np
    k = max(1, int(round(res / hm.res)))
    top = np.nan_to_num(hm.top, nan=-np.inf)
    if keep is not None:
        top = np.where(keep, top, -np.inf)
    r, c = top.shape
    r2, c2 = -(-r // k), -(-c // k)
    pad = np.full((r2 * k, c2 * k), -np.inf)
    pad[:r, :c] = top
    pooled = pad.reshape(r2, k, c2, k).max(axis=(1, 3))
    cells = {(int(i), int(j)): float(pooled[i, j]) + hm.ground_level
             for i, j in zip(*np.nonzero(pooled >= min_height))}
    return HeightField(hm.origin, k * hm.res, cells, name, margin)
