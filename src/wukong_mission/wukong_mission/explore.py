# Copyright 2026 Yue Zhang
# SPDX-License-Identifier: Apache-2.0
"""
Fly only through space seen to be empty, facing the way the drone goes.

docs/OBSTACLE_AVOIDANCE.md, principles 3 and 4, L2. Routes are still planned
on the optimistic map (pathplan.Planner: known buildings and the unseen part
of the target are no-fly, other space is not), then cut to the part whose
swept volume lies in voxels seen free (voxels.VoxelMap). The drone flies that
part facing the way it goes, looks ahead, and decides again: what it then
sees decides whether the rest can follow.
航线仍在乐观的地图上规划（已知建筑和目标没看到的部分禁飞，其余不禁），再截取扫过的
空间全部在确认为空的体素里的那一段。飞机朝着前进方向飞完这一段，向前看，再重新决定：
看到的结果决定后面能不能继续。
"""

from dataclasses import dataclass
import math
from typing import Callable, Dict, List, Optional, Sequence, Tuple

from wukong_flight.skills import GoTo, Skill, TakePhoto
from wukong_perception.geometry import CAMERA_OFFSET_FRD, compass, DEPTH_RANGE
from wukong_perception.voxels import VoxelConfig, VoxelMap

Point3 = Tuple[float, float, float]      # north, east, altitude


@dataclass(frozen=True)
class Stop:
    """
    A place to fly to, the point to face there, and what to do on arrival.

    home: instead, go back above the takeoff point the way home (goal unused),
    e.g. to change altitude in the open column. home 为真时改为沿回家的路线回到
    起飞点上方（不用 goal），例如为了在开阔竖直通道里改变高度。
    """

    goal: Point3
    face: Optional[Tuple[float, float]]
    actions: Tuple[Skill, ...]
    label: str = ''
    home: bool = False


def stops_of(skills: Sequence[Skill]) -> List[Stop]:
    """
    Return the stops of a photo plan: each viewpoint with the photos taken there.

    The waypoints between viewpoints, and the way home after the last photo,
    are left out: the way to each stop is planned again from wherever the
    drone then is. 返回拍照计划中的各个视点及其照片；视点之间的航点和最后的回家路线
    不保留，到每个视点的路线从飞机当时所在的位置重新规划。
    """
    out: List[Stop] = []
    last: Optional[GoTo] = None
    for s in skills:
        if isinstance(s, GoTo):
            last = s
        elif isinstance(s, TakePhoto) and last is not None:
            goal = (last.north, last.east, last.altitude)
            if out and out[-1].goal == goal and out[-1].face == last.look_at:
                prev = out.pop()
                out.append(Stop(goal, prev.face, prev.actions + (s,), prev.label))
            else:
                out.append(Stop(goal, last.look_at, (s,), s.label))
    return out


@dataclass(frozen=True)
class ExploreConfig:
    # What a move sweeps must be seen free: an upright cylinder, the x500's
    # ~0.5 m plus 1 m for position error, sway and overshoot across, and its
    # ~0.15 m plus 0.6 m (the barometer drifts ~0.45 m) above and below. Not a
    # 1.5 m sphere: a level camera sees at most 29 deg up, and on a 20 deg climb
    # the top of such a sphere comes into view only ~9.6 m ahead (4.2 m for
    # this cylinder). 移动时扫过、必须确认为空的竖直圆柱：水平方向机体约 0.5 米加 1 米
    # （定位误差、晃动、超调），竖直方向约 0.15 米加 0.6 米（气压计漂移约 0.45 米）。不用
    # 1.5 米的球：水平相机向上最多看 29 度，20 度爬升时球顶要到前方约 9.6 米才进入视野
    # （这个圆柱是 4.2 米）。
    radius: float = 1.5
    half_height: float = 0.75
    stop_short: float = 1.0     # m, stop this far before what is not seen free
    min_step: float = 1.0       # m, a shorter partial move is not worth making
    body: float = 0.5           # m, where the drone has been is free this far round
    turn_deg: float = 10.0      # turn on the spot first when the heading changes more
    # Off: outside the open column climbs and descents are at most MAX_SLOPE_DEG,
    # so the camera sees where the drone goes as it goes (docs/OBSTACLE_AVOIDANCE.md,
    # section 3). On, for measuring only: a steeper leg, even straight up or down,
    # is flown as it is wherever the voxel map has its swept volume seen free
    # already, though the camera does not see it then.
    # 关闭时，竖直通道以外的升降坡度不超过 MAX_SLOPE_DEG，相机边飞边看得到要去的地方。打开
    # 只用于测量：扫过的空间在体素地图里已确认为空时，更陡的一段（包括竖直升降）照原样飞，
    # 尽管飞的时候相机看不到。
    steep_seen_free: bool = False
    # Climbs and descents outside the open column are no steeper than the
    # camera sees the swept volume under (over) as it goes, within the depth
    # range (max_slope_deg), and start after flying straight on, level, for
    # lead_in metres (sloped): in open air, from a hover, a descent did not
    # start at all after 2 m level, and went down whole after 3 m.
    # 竖直通道以外的升降：坡度不超过相机边飞边在有效距离内看得到扫过空间底部（顶部）的坡度
    # （max_slope_deg），并且先直线平飞 lead_in 米再开始：在空旷处从悬停开始，平飞 2 米后
    # 下降根本开始不了，平飞 3 米后一次降到底。
    depth_range: float = DEPTH_RANGE
    lead_in: float = 3.5

    @property
    def max_slope_deg(self) -> float:
        """Return the steepest climb or descent for this depth range (seen_slope_deg)."""
        return seen_slope_deg(self.depth_range, self.radius, self.half_height)


def reach(voxels: VoxelMap, start: Sequence[float], route: Sequence[Point3],
          cfg: ExploreConfig = ExploreConfig()) -> Tuple[List[Point3], bool]:
    """
    Return the part of route that may be flown now, and whether that is all of it.

    route: the waypoints after start, as pathplan.Planner.path gives them. The
    part ends at the last waypoint whose leg is seen free all the way, or
    stop_short before the first voxel that is not, if that is at least
    min_step on. 返回现在可以飞的那一段，以及是否就是整条航线。
    """
    out: List[Point3] = []
    cur = tuple(float(v) for v in start)
    for p in route:
        d = voxels.first_blocked(cur, p, cfg.radius, cfg.half_height)
        if d is None:
            out.append(tuple(p))
            cur = tuple(p)
            continue
        keep = d - cfg.stop_short
        length = math.dist(cur, p)
        if keep >= cfg.min_step and length > 1e-6:
            k = keep / length
            out.append(tuple(round(cur[i] + k * (p[i] - cur[i]), 2) for i in range(3)))
        return out, False
    return out, True


# Steepest climb or descent class A flies outside the open column: a level
# camera sees 29 deg up and down, less a margin for pitching forward as it
# speeds up. A 级在竖直通道以外的最大爬升、下降坡度：水平相机上下各看 29 度，减去加速
# 时机身前倾的余量。
MAX_SLOPE_DEG = 20.0
# A slope planned at the limit, cut short where its way stops being seen free
# and rounded to the centimetre, can rise a few millimetres more than it may.
# 按上限规划的坡度在确认为空的地方截断、取整到厘米后，可能多出几毫米。
SLOPE_TOLERANCE = 0.01      # m
# The lowest (highest) ray of the depth frames mapped in flight: the camera's
# 29 deg less a degree, as they are sampled every FLIGHT_STRIDE pixels.
# 飞行中建图的深度帧最低（最高）的射线：相机的 29 度，减去隔像素取样少掉的约 1 度。
FRAME_VIEW_DEG = 28.0
# The depth frames' half width, as FRAME_VIEW_DEG: 36.5 deg (73 deg across) less
# a degree. 深度帧的半宽，同 FRAME_VIEW_DEG：36.5 度（全宽 73 度）减去约 1 度。
FRAME_SIDE_DEG = 35.5
# A leg rising or falling no more steeply than this flies as level: it needs
# no level start (sloped). 坡度不超过这么多的一段按平飞对待，不需要先平飞。
LEVEL_DEG = 5.0
# Legs on, in the same direction, whose rise per metre differs by no more than
# this are one slope (sloped). 同一方向上、每米升降相差不超过这么多的相邻几段算同一个坡。
SAME_GRADE = 0.02
# A level start shorter than this is none, and one must end this far before its
# slope does (sloped).
MIN_LEAD = 0.05     # m


def seen_slope_deg(depth_range: float = DEPTH_RANGE, radius: float = 1.5,
                   half_height: float = 0.75) -> float:
    """
    Return the steepest climb or descent whose swept volume the camera sees as it goes.

    What the upright body sweeps on a slope reaches radius x slope +
    half_height below (above) the path, and a voxel counts if any part of it
    is in there. Under the point the drone has got to, the camera saw that
    from far enough back along the same slope, and no further back than the
    depth range less a metre. With 18.5 m that allows more than MAX_SLOPE_DEG;
    with 10 m, 18.1 deg. Simulated in open air at 10 m, after a level start:
    a 6.5 m descent at 18.1 deg went down whole, at 19 deg it stopped after
    3.9 m, at 20 deg after 3.1 m. The camera is 0.26 m above the body, so the
    descent is the harder. Under 3.4 m, none: only level, and up or down in
    the open column. 返回相机边飞边看得到扫过空间的最大升降坡度。竖直圆柱在坡上
    扫过的空间比航线低（高）半径 × 坡度 + 半高，体素只要有一部分在里面就算。飞机所到之处
    的下方，相机要从同一坡上足够靠后的地方看到，又不能比有效距离减 1 米更远：18.5 米时
    超过 MAX_SLOPE_DEG；10 米时为 18.1 度。在空旷处、10 米、平飞起步后模拟：18.1 度时
    6.5 米的下降一次飞完，19 度在 3.9 米后停下，20 度在 3.1 米后。相机比机身高 0.26 米，
    所以下降更难。不到 3.4 米时为 0：只能平飞，以及在竖直通道里升降。
    """
    view = math.radians(FRAME_VIEW_DEG)
    back = (depth_range - 1.0) * math.cos(view)
    if back <= 0.0:
        return 0.0                     # nothing seen in time: level only
    below = half_height + VoxelConfig().res / 2 - CAMERA_OFFSET_FRD[2]   # FRD: down is +
    t = (back * math.tan(view) - below) / (back + radius)
    return min(MAX_SLOPE_DEG, math.degrees(math.atan(max(t, 0.0))))


def too_steep(a: Sequence[float], b: Sequence[float], max_slope_deg: float = MAX_SLOPE_DEG
              ) -> bool:
    """Return whether the leg a -> b climbs or descends more steeply than max_slope_deg."""
    k = math.tan(math.radians(max_slope_deg))
    return abs(b[2] - a[2]) > k * math.dist(a[:2], b[:2]) + SLOPE_TOLERANCE


def sloped(start: Sequence[float], route: Sequence[Point3], free: Callable[[Point3, Point3], bool],
           steep_ok: Callable[[Point3, Point3], bool], max_slope_deg: float = MAX_SLOPE_DEG,
           lead_in: float = 0.0, seen: Optional[Callable[[Point3, Point3], bool]] = None,
           before: Optional[Sequence[float]] = None,
           why: Optional[List[tuple]] = None) -> Optional[List[Point3]]:
    """
    Return route with every climb or descent at most max_slope_deg, or None if it cannot be.

    A level camera sees at most 29 deg up and down, so class A changes altitude
    only on a slope it can see ahead (docs/OBSTACLE_AVOIDANCE.md, L0), except
    where steep_ok(a, b) (in the open column above the takeoff point; class A+D also
    straight down, and back up a column it came down). A leg
    too steep gets the run it needs by the shortest of: backing off first,
    overshooting and coming back, taking it from the next leg (a climb) or the
    one before (a descent), or climbing or descending in another direction and
    coming back level. free(a, b): whether a leg is clear on the planner's map.
    水平相机向上向下最多看 29 度，A 级只在前方看得见的坡度上改变高度（起飞点上方的开阔
    竖直通道除外）。太陡的一段取以下办法中最短的一个来获得所需的水平距离：先后退、冲过头
    再飞回来、从下一段（爬升）或上一段（下降）借、或者朝别的方向升降再平飞回来。

    lead_in: a climb or descent outside the open column also starts after
    flying straight on, level, this far in its direction, unless seen(a, b)
    says what it sweeps is seen free already. What the body sweeps reaches
    below (above) the path, and where the slope starts the camera has seen
    that only from the straight run before it: in open air, from a hover, a
    descent did not start at all after 2 m level, and went down whole after
    3 m. Where the route does not fly straight on that far before a slope, the
    slope is given that much more run, and the level start is flown first.
    before: the point the drone came straight on from to start, if it did
    (None: it turned there, or has only climbed). why: given a list and
    returning None, it gets ('leg', a, b, run needed) for the leg that has
    no slope, then (option, a, b, 'steep' or 'blocked') for each way tried
    and its first leg that failed. lead_in：竖直通道以外的升降还要先沿它的方向直线平飞这么远，除非
    seen(a, b) 说明它扫过的空间已确认为空。机身扫过的空间比航线低（高），坡开始的地方
    下面，相机只能从前面那段直线上看到：在空旷处从悬停开始，平飞 2 米后下降根本开始不了，
    平飞 3 米后一次降到底。航线在坡前没有直飞这么远时，给这段坡多这么多水平距离，先飞
    平的一段。before：飞机直线飞到起点之前所在的点（在起点转了向或者只是升降过时为
    None）。
    """
    k = math.tan(math.radians(max_slope_deg))
    level = math.tan(math.radians(LEVEL_DEG))
    pts: List[Point3] = [tuple(float(v) for v in start[:3])] + [tuple(p) for p in route]
    known: Dict[Tuple[Point3, Point3], bool] = {}

    def lead(seq: List[Point3], j: int) -> float:
        """Return how much straight level run leg j of seq still needs before it."""
        a, b = seq[j - 1], seq[j]
        run = math.dist(a[:2], b[:2])
        if (lead_in <= 0.0 or run < 0.1 or abs(b[2] - a[2]) <= level * run
                or steep_ok(a, b)):
            return 0.0
        if seen is not None:
            if (a, b) not in known:
                known[(a, b)] = seen(a, b)
            if known[(a, b)]:
                return 0.0
        # Back from a: first legs of this same slope, begun before (where it
        # begins it needs the level start too), then the level run before that.
        # A climb or descent of another slope is no level start: what it swept
        # was below (above) a path at another height. 从 a 往回：先是同一坡度、更早开始
        # 的几段（坡开始的地方同样需要先平飞），再往前是平飞的一段。坡度不同的升降不算平飞：
        # 它扫过的空间在另一个高度的航线下方（上方）。
        u, grade = _unit(a, b), (b[2] - a[2]) / run
        back = [(seq[m - 1], seq[m]) for m in range(j - 1, 0, -1)]
        if before is not None:
            back.append((tuple(before[:3]), seq[0]))
        straight, same_slope = 0.0, True
        for p, q in back:
            if not _same_way(p, q, u):
                break
            r = math.dist(p[:2], q[:2])
            if abs(q[2] - p[2]) <= level * r:
                straight += r
                same_slope = False
            elif not (same_slope and abs((q[2] - p[2]) / r - grade) <= SAME_GRADE):
                break
        return max(0.0, lead_in - straight)

    def ok_leg(seq: List[Point3], j: int) -> bool:
        a, b = seq[j - 1], seq[j]
        run = max(math.dist(a[:2], b[:2]) - lead(seq, j), 0.0)
        steep = abs(b[2] - a[2]) > k * run + 1e-6
        return (not steep or steep_ok(a, b)) and free(a, b)

    i, changes = 1, 0
    while i < len(pts):
        a, b = pts[i - 1], pts[i]
        if ok_leg(pts, i) or not free(a, b) and not _steep(a, b, k):
            i += 1                     # clear, or blocked for another reason: left as it is
            continue
        changes += 1
        if changes > 4 * len(route) + 8:
            return None                # going round in circles; 改来改去没有结果
        best = None
        extra = lead_in if lead(pts, i) > 0.0 else 0.0
        tried = []
        for name, lo, hi, new in _slope_options(pts, i, k, extra):
            cand = pts[:lo] + new + pts[hi:]
            bad = next((j for j in range(max(lo, 1), min(lo + len(new) + 1, len(cand)))
                        if not ok_leg(cand, j)), None)
            if bad is None:
                length = sum(math.dist(p, q) for p, q in zip(cand, cand[1:]))
                if best is None or length < best[0]:
                    best = (length, cand)
            else:
                p, q = cand[bad - 1], cand[bad]
                tried.append((name, p, q, 'blocked' if not free(p, q) else 'steep'))
        if best is None:
            if why is not None:
                why.append(('leg', a, b, abs(b[2] - a[2]) / k + extra if k > 0 else math.inf))
                why.extend(tried)
            return None
        pts = best[1]
        i = 1                          # check the whole route again
    # The level starts. 先飞平的一段。
    # Each lies inside its leg, and the slope after it is not looked at again. A start
    # placed past the slope's end turned the next leg back on itself, which asked for a
    # start of its own, and so on: the route grew without end and the decision never
    # returned (Gazebo, 2026-12-07).
    i = 1
    while i < len(pts):
        a, b = pts[i - 1], pts[i]
        need = lead(pts, i)
        if MIN_LEAD < need < math.dist(a[:2], b[:2]) - MIN_LEAD:
            u = _unit(a, b)
            p = (a[0] + u[0] * need, a[1] + u[1] * need, a[2])
            if free(a, p) and free(p, b) and not _steep(p, b, k * (1 + 1e-6)):
                pts.insert(i, p)
                i += 1                     # past the slope it starts
        i += 1
    return [tuple(round(v, 2) for v in p) for p in pts[1:]]


def _steep(a: Sequence[float], b: Sequence[float], k: float) -> bool:
    return abs(b[2] - a[2]) > k * math.dist(a[:2], b[:2]) + 1e-6


def _same_way(p: Sequence[float], q: Sequence[float], u: Tuple[float, float],
              tol_deg: float = 5.0) -> bool:
    """Return whether the leg p -> q goes along horizontal unit u (within tol_deg)."""
    run = math.dist(p[:2], q[:2])
    if run < 0.1:
        return False
    return ((q[0] - p[0]) * u[0] + (q[1] - p[1]) * u[1]) / run >= math.cos(math.radians(tol_deg))


def _slope_options(pts: List[Point3], i: int, k: float, extra: float = 0.0):
    """
    Yield (name, lo, hi, points): ways to give leg i (pts[i-1] -> pts[i]) the run it needs.

    Climbs and descents alike may back off first or overshoot and come back,
    and a leg with too little run of its own, not only a vertical one, may
    climb or descend another way and come back level: behind a row, 9 m down
    from above the ridge, the way on and back was past the geofence and
    backing off went into the house. extra: run for a level start on top
    (sloped's lead_in). 爬升、下降都可以先后退，或冲过头再飞回来；水平距离不够的一段
    （不只是竖直的）也可以朝别的方向升降再平飞回来：在联排背面从屋脊上方下降 9 米时，冲过头
    再回来超出了地理围栏，先后退则进了房子。extra：另加先平飞的距离。
    """
    if k <= 0.0:
        return                         # no slope can be seen: none to give
    a, b = pts[i - 1], pts[i]
    run, rise = math.dist(a[:2], b[:2]), b[2] - a[2]
    need = abs(rise) / k + extra + 0.01
    ahead = [] if run < 0.1 else [((b[0] - a[0]) / run, (b[1] - a[1]) / run)]
    turns = [(math.cos(math.pi * m / 4), math.sin(math.pi * m / 4)) for m in range(8)]

    def at(p, d, s, z):
        return (p[0] + d[0] * s, p[1] + d[1] * s, z)

    def way(d):
        return compass(math.degrees(math.atan2(d[1], d[0])))
    for d in ahead:                                           # back off first
        yield 'back off', i, i, [at(a, d, -(need - run), a[2])]
    for d in ahead:                                           # overshoot, come back
        yield 'overshoot', i, i, [at(b, d, need - run, b[2])]
    if rise > 0:
        if i + 1 < len(pts) and abs(pts[i + 1][2] - b[2]) < 1e-6:   # along the next leg
            c = pts[i + 1]
            s = _farther_along(a, b, c, need)
            if s is not None:
                yield 'along the next leg', i, i + 1, [at(b, _unit(b, c), s, b[2])]
        if run < 0.1:                                         # climb another way, come back
            for d in turns:
                q = at(a, d, need, b[2])
                yield ((f'climb heading {way(d)}', i, i + 1, [q]) if i + 1 < len(pts)
                       else (f'climb heading {way(d)}', i, i, [q]))
        elif run < need:
            for d in turns:
                yield f'climb heading {way(d)}', i, i, [at(a, d, need, b[2])]
    else:
        if i >= 2 and abs(pts[i - 2][2] - a[2]) < 1e-6:      # along the leg before
            p = pts[i - 2]
            s = _farther_along(b, a, p, need)
            if s is not None:
                yield 'along the leg before', i - 1, i, [at(a, _unit(a, p), s, a[2])]
        if run < 0.1:                                         # descend another way
            for d in turns:
                q = at(b, d, -need, a[2])
                yield ((f'descend heading {way(d)}', i - 1, i, [q]) if i >= 2
                       else (f'descend heading {way(d)}', i, i, [q]))
        elif run < need:
            for d in turns:
                yield f'descend heading {way(d)}', i, i, [at(b, d, -need, a[2])]


def _unit(a: Sequence[float], b: Sequence[float]) -> Tuple[float, float]:
    d = math.dist(a[:2], b[:2])
    return ((b[0] - a[0]) / d, (b[1] - a[1]) / d) if d > 1e-9 else (1.0, 0.0)


def _farther_along(fixed: Point3, b: Point3, c: Point3, need: float) -> Optional[float]:
    """Return how far along b -> c a point is first need from fixed (horizontally), or None."""
    length = math.dist(b[:2], c[:2])
    u = _unit(b, c)
    s = 0.0
    while s <= length:
        if math.dist(fixed[:2], (b[0] + u[0] * s, b[1] + u[1] * s)) >= need:
            return s
        s += 0.25
    return None


def legs_facing_ahead(start: Sequence[float], heading: float, waypoints: Sequence[Point3],
                      face: Optional[Tuple[float, float]] = None,
                      cfg: ExploreConfig = ExploreConfig()) -> List[GoTo]:
    """
    Return GoTo skills that fly each leg facing the way it goes.

    The depth camera looks straight ahead, so the drone sees each leg as it
    flies it (L3). GoTo turns towards look_at as its leg starts, so a turn of
    more than turn_deg is made on the spot first. A leg with no horizontal
    part (a climb above the takeoff point) keeps the heading. face: the point
    to look at after the last waypoint, or None. heading: the drone's heading
    at start, radians from north. 每段都朝着前进方向飞：深度相机朝前，边飞边看到
    这一段。GoTo 在开始时转向 look_at，所以转角超过 turn_deg 时先原地转向。没有水平
    分量的一段（起飞点上方的升降）保持航向。
    """
    out: List[GoTo] = []
    cur = tuple(float(v) for v in start[:3])
    for p in waypoints:
        dn, de = p[0] - cur[0], p[1] - cur[1]
        if math.hypot(dn, de) < 0.1:
            out.append(GoTo(*p))
            cur = tuple(p)
            continue
        ahead = math.atan2(de, dn)
        look = (round(p[0] + 10.0 * math.cos(ahead), 2), round(p[1] + 10.0 * math.sin(ahead), 2))
        turn = abs((ahead - heading + math.pi) % (2 * math.pi) - math.pi)
        if turn > math.radians(cfg.turn_deg):
            here = tuple(round(v, 2) for v in cur)
            out.append(GoTo(*here, look_at=(round(here[0] + 10.0 * math.cos(ahead), 2),
                                            round(here[1] + 10.0 * math.sin(ahead), 2))))
        out.append(GoTo(*p, look_at=look))
        heading, cur = ahead, tuple(p)
    if face is not None:
        out.append(GoTo(*cur, look_at=face))
    return out


def back_along(trail: Sequence[Point3], here: Sequence[float],
               free: Optional[Callable[[Point3, Point3], bool]] = None) -> List[Point3]:
    """
    Return the way back from here along the trail flown, ending above the takeoff point.

    Class A goes home the way it came (docs/OBSTACLE_AVOIDANCE.md, L5): every
    leg was flown, so it is known to be clear, and flown in reverse it is
    seen ahead again. trail: the points flown through in order, the first
    above the takeoff point. Points the drone is already at, and points on
    a straight line between their neighbours, are left out; given free(a, b)
    (the plan check's test of a leg), only where the straightened leg passes
    it too: a leg at the margin, straightened by a few millimetres, is checked
    at other points along it and may fail. A 级原路返回：每一段都飞过，已知可飞；
    倒着飞时也朝前看得见。trail 是按顺序飞过的点，第一个在起飞点上方。省略飞机已经所在的
    点和夹在一条直线中间的点；给了 free(a, b)（计划检查对一段航线的检查）时，只在拉直后
    的一段同样通过检查时省略：贴着余量的一段拉直几毫米后，检查的取样点变了，可能不通过。
    """
    path = [tuple(float(v) for v in here[:3])]      # here, then the waypoints
    for p in (tuple(q) for q in reversed(trail)):
        if math.dist(path[-1], p) < 0.1:
            continue
        if (len(path) > 1 and _between(path[-2], path[-1], p)
                and (free is None or free(path[-2], p))):
            path[-1] = p                               # straight on: no stop needed
        else:
            path.append(p)
    return path[1:]


def _between(a: Point3, b: Point3, c: Point3, tol: float = 0.05) -> bool:
    """Return whether b lies on the straight segment a -> c (within tol metres)."""
    ac = [c[i] - a[i] for i in range(3)]
    length = math.sqrt(sum(v * v for v in ac))
    if length < 1e-9:
        return False
    t = sum((b[i] - a[i]) * ac[i] for i in range(3)) / (length * length)
    if not 0.0 <= t <= 1.0:
        return False
    return math.dist(b, tuple(a[i] + t * ac[i] for i in range(3))) <= tol
