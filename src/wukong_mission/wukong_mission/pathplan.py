# Copyright 2026 Yue Zhang
# SPDX-License-Identifier: Apache-2.0
"""
Paths around buildings of any shape, and viewpoints that can see a gutter.

Everything is checked against the inflated no-fly zones of a Limits (the same
ones check_plan() uses), so a path found here also passes the check.
Plain Python: grids here are at most a few hundred cells a side (but for
PointSight, a voxel grid of the points seen).
任意形状建筑周围的路径规划和视点选择；使用与 check_plan() 相同的禁飞区，
所以这里找到的路径也能通过检查。
"""

from dataclasses import dataclass
import heapq
import math
from typing import Callable, Dict, List, Optional, Sequence, Tuple, TYPE_CHECKING

import numpy as np

from wukong_flight.skills import column_part, HeightField, in_column, Limits, margin_of, on_lot

if TYPE_CHECKING:
    from wukong_perception.geometry import Eave

Point3 = Tuple[float, float, float]      # north, east, altitude
CAMERA_ABOVE_BODY = 0.26                 # m, x500_depth camera mount
GIMBAL_ABOVE_BODY = 0.07                 # m, the gimbal camera's lens (geometry.GIMBAL_PIVOT_FRD)


class Planner:
    """Path finding and visibility against one set of limits."""

    def __init__(self, limits: Limits, grid: float = 0.5, step: float = 0.25,
                 home: Optional[Tuple[float, float]] = None) -> None:
        self.limits = limits
        self.zones = [z.inflated(margin_of(z, limits)) for z in limits.no_fly]
        self.grid = grid
        self.step = step
        # The takeoff point, if paths must keep within max_distance of it, as
        # check_plan() requires (a detour round a row's end once went past it).
        # 起飞点：给出时路径也要在 max_distance 以内，与 check_plan() 一致（绕过联排一端的
        # 路线曾超出）。
        self.home = home
        # Where the body is wholly inside the open column above it, the zones' parts
        # inside the column, as check_plan() counts them (Limits.column_radius).
        # 机体整个在起飞通道内时，只算禁飞区在通道内的部分，与 check_plan() 一致。
        self.inner: Optional[list] = None
        if home is not None and limits.column_radius > 0.0:
            parts = ((column_part(z, home, limits.column_radius), margin_of(z, limits))
                     for z in limits.no_fly)
            self.inner = [z.inflated(m) for z, m in parts if z is not None]

    def zones_at(self, p: Sequence[float]) -> list:
        """Return the inflated zones that count at p: in the open column, their parts in it."""
        if self.inner is not None and in_column(self.limits, self.home, p):
            return self.inner
        return self.zones

    # -- collision --------------------------------------------------------------------

    def free(self, p: Point3) -> bool:
        lim = self.limits
        if not lim.min_altitude <= p[2] <= lim.max_altitude:
            return False
        if (self.home is not None
                and math.hypot(p[0] - self.home[0], p[1] - self.home[1]) > lim.max_distance):
            return False
        if not on_lot(lim.lot, p[0], p[1]):
            return False
        return not any(z.contains(*p) for z in self.zones_at(p))

    def segment_free(self, a: Point3, b: Point3) -> bool:
        n = max(1, int(math.ceil(math.dist(a, b) / self.step)))
        return all(self.free(tuple(a[k] + (b[k] - a[k]) * i / n for k in range(3)))
                   for i in range(n + 1))

    def why_blocked(self, a: Point3, b: Point3) -> Optional[str]:
        """
        Return what first blocks the segment a -> b, and where, or None if it is free.

        For the log: the same test as segment_free, saying which limit or zone.
        用于日志：与 segment_free 相同的检查，说明是哪个限制或禁飞区，在哪里。
        """
        lim = self.limits
        n = max(1, int(math.ceil(math.dist(a, b) / self.step)))
        for i in range(n + 1):
            p = tuple(a[k] + (b[k] - a[k]) * i / n for k in range(3))
            if p[2] < lim.min_altitude:
                return f'below {lim.min_altitude:g} m'
            if p[2] > lim.max_altitude:
                return f'above {lim.max_altitude:g} m'
            if (self.home is not None and math.hypot(p[0] - self.home[0], p[1] - self.home[1])
                    > lim.max_distance):
                return f'more than {lim.max_distance:g} m from home'
            if not on_lot(lim.lot, p[0], p[1]):
                return f'off the lot at N {p[0]:.1f} E {p[1]:.1f}'
            for z in self.zones_at(p):
                if z.contains(*p):
                    return (f'{z.name or "a no-fly zone"} with its margin, at N {p[0]:.1f} '
                            f'E {p[1]:.1f} alt {p[2]:.1f}')
        return None

    # -- paths ----------------------------------------------------------------------

    def path(self, start: Point3, goal: Point3, search_margin: float = 20.0
             ) -> Optional[List[Point3]]:
        """
        Waypoints from start to goal (start excluded, goal included), or None.

        Straight if clear. Otherwise change altitude where a vertical move is
        clear (at the start or at the goal) and go round obstacles at one
        altitude, on a grid (A*), shortened by line-of-sight.
        直线可行就走直线；否则在起点或终点处垂直升降，在一个高度上用 A* 绕行，再拉直。

        The altitudes tried: the goal's, the start's, over the top of everything
        on the straight line (across a townhouse row), then a metre at a time
        above both up to the ceiling. Where a crown on the line stands taller than
        the ceiling, there is no going over the top: in the owner's scene in
        Gazebo (2026-12-12), one of the site prior's, 18.4 m high, stood between a
        photo's viewpoint 9.9 m up at the back of the house and a porch canopy's,
        6.5 m up by the takeoff point. The way was closed at both their heights and
        at 10.9 m, and the canopy was not photographed; round the crown at 11.9 m
        it was clear.
        """
        if not self.free(goal):
            return None
        if self.segment_free(start, goal):
            return [goal]
        alts = [goal[2], start[2]]
        over = self._overfly_altitude(start, goal)
        if over is not None:
            alts.append(over)
        low = max(start[2], goal[2])
        alts += [round(low + k, 2) for k in range(1, int(self.limits.max_altitude - low) + 1)]
        for alt in dict.fromkeys(alts):
            a = (start[0], start[1], alt)
            b = (goal[0], goal[1], alt)
            if not (self.segment_free(start, a) and self.segment_free(b, goal)):
                continue
            mid = self._astar(a, b, search_margin)
            if mid is None:
                continue
            route = self._shorten(start, [a] + mid + [b, goal])
            # Verify every leg exactly as check_plan() will. 按 check_plan 的方式逐段复核。
            legs = [start] + route
            if all(self.segment_free(p, q) for p, q in zip(legs, legs[1:])):
                return route
        return None

    def _overfly_altitude(self, a: Point3, b: Point3) -> Optional[float]:
        """Lowest altitude clear of every zone along the straight line a-b, or None."""
        n = max(1, int(math.ceil(math.dist(a[:2], b[:2]) / self.step)))
        top = -math.inf
        for i in range(n + 1):
            p = (a[0] + (b[0] - a[0]) * i / n, a[1] + (b[1] - a[1]) * i / n)
            for z in self.zones:
                h = getattr(z, 'height_at', None)
                if h is not None:
                    t = h(*p)
                    if t is not None:
                        top = max(top, t)
                elif z.contains(p[0], p[1], -math.inf):
                    top = max(top, z.top)
        if top == -math.inf:
            return None
        alt = round(top + 0.5, 2)
        return alt if alt <= self.limits.max_altitude else None

    def _astar(self, a: Point3, b: Point3, margin: float) -> Optional[List[Point3]]:
        g, alt = self.grid, a[2]
        n0 = min(a[0], b[0]) - margin
        e0 = min(a[1], b[1]) - margin
        rows = int((max(a[0], b[0]) + margin - n0) / g) + 1
        cols = int((max(a[1], b[1]) + margin - e0) / g) + 1

        def center(c):
            return (n0 + (c[0] + 0.5) * g, e0 + (c[1] + 0.5) * g, alt)

        def cell(p):
            return (int((p[0] - n0) / g), int((p[1] - e0) / g))
        blocked: Dict[Tuple[int, int], bool] = {}

        def ok(c):
            if not (0 <= c[0] < rows and 0 <= c[1] < cols):
                return False
            if c not in blocked:
                blocked[c] = not self.free(center(c))
            return not blocked[c]
        s, t = cell(a), cell(b)
        blocked[s] = blocked[t] = False

        def at(c):
            # The start and the goal stand where they are, not at their cells' centres.
            return a if c == s else b if c == t else center(c)
        frontier = [(0.0, s)]
        came = {s: None}
        cost = {s: 0.0}
        while frontier:
            _, c = heapq.heappop(frontier)
            if c == t:
                out = []
                while c is not None and c != s:
                    out.append(at(c))
                    c = came[c]
                return out[::-1]
            for di in (-1, 0, 1):
                for dj in (-1, 0, 1):
                    if di == dj == 0:
                        continue
                    nb = (c[0] + di, c[1] + dj)
                    if not ok(nb):
                        continue
                    # No corner cutting: a diagonal step needs both side cells free.
                    # 斜向移动时两侧的格子也必须可飞，避免擦过障碍物的角。
                    if di and dj and not (ok((c[0] + di, c[1])) and ok((c[0], c[1] + dj))):
                        continue
                    # The step out of the start's cell, and the one into the goal's,
                    # as they will be flown: from the start itself, to the goal itself.
                    # On tree_corner in Gazebo (20261217-105534) the drone stood 5 cm
                    # south of a crown's margin after a photo; the way out went by the
                    # centre of the cell to the north-east, the leg to it from where
                    # the drone stood cut the margin, and no way was found to any of
                    # nine viewpoints, east and south being free.
                    if (c == s or nb == t) and not self.segment_free(at(c), at(nb)):
                        continue
                    nc = cost[c] + math.hypot(di, dj)
                    if nc < cost.get(nb, math.inf):
                        cost[nb] = nc
                        came[nb] = c
                        heapq.heappush(frontier, (nc + math.hypot(nb[0] - t[0], nb[1] - t[1]),
                                                  nb))
        return None

    def _shorten(self, start: Point3, pts: List[Point3]) -> List[Point3]:
        """Greedy line-of-sight: from each point, jump to the farthest visible one."""
        out, cur, k = [], start, 0
        while k < len(pts):
            j = len(pts) - 1
            while j > k and not self.segment_free(cur, pts[j]):
                j -= 1
            cur = pts[j]
            out.append((round(cur[0], 2), round(cur[1], 2), round(cur[2], 2)))
            k = j + 1
        return out


def route_home(planner: Planner, pos: Point3, home: Tuple[float, float],
               climbs: Sequence[float] = (0.0, 2.0, 4.0)) -> Optional[List[Point3]]:
    """
    Plan a checked route from pos to above home, at the current altitude or higher.

    The ReturnHome that follows then only descends. 规划从当前位置回到起飞点上方的
    安全路线，之后的 ReturnHome 只需要下降。
    """
    for up in climbs:
        route = planner.path(pos, (home[0], home[1], round(pos[2] + up, 2)))
        if route is not None:
            return route
    return None


# -- seeing a gutter ------------------------------------------------------------------------

@dataclass(frozen=True)
class ViewConfig:
    standoffs: Tuple[float, ...] = (4.5, 5.5, 6.5, 8.0)   # m out from the eave
    # m above the gutter lip; the camera sits 0.26 m higher still. From 0.9 m
    # at 4.5 m the gutter is ~14.5 deg below centre and the camera looks a
    # little into the channel (from 0.6 m up, clean gutters often showed only
    # their outer face: "unclear"). 视点比水槽外沿高 0.9 米起（相机再高 0.26 米），
    # 能看到一点槽内；0.6 米时干净的水槽常常只看到外侧面，被判为“看不清”。
    aboves: Tuple[float, ...] = (0.9, 1.2, 1.6, 2.0)
    max_down_deg: float = 16.0      # camera half vertical FOV is ~21 deg; keep a margin
    shifts: Tuple[float, ...] = (0.0, 1.0, -1.0)          # m along the eave
    # The viewpoint ladder's side view (OBSTACLE_AVOIDANCE.md, L1), when none
    # of the above works: further along the eave, looking at the gutter at an
    # angle past a crown in front of it. At 6 m along and 8 m out the camera is
    # 10 m from the gutter, about 7 mm a pixel.
    side_shifts: Tuple[float, ...] = (2.0, -2.0, 3.0, -3.0, 4.0, -4.0, 5.0, -5.0, 6.0, -6.0)
    # Points along the segment a side view is judged by: no fewer, nor further apart (m).
    side_points: int = 7
    side_step: float = 0.1
    # The share of them it must see: 3 of 7. The prediction is strict where a side
    # view is used, by a crown's edge: any voxel holding a point blocks a ray. In
    # Gazebo (tree_corner) the best side view it gave 3 of 7 saw 6 of 7 in the scene.
    side_seen: float = 0.4
    # m: and where something hides part of the segment, at least this much of it in one
    # piece, as from above (AboveConfig.beside_least). Of 0.94 m of gutter with a conifer
    # against it two fifths showed: the model called one such photo unclear, another
    # clean. Of 1.15 m half showed, 0.34 m left of the conifer and the rest right of it
    # (20261220-101026): unclear.
    side_least: float = 0.5
    # m out from the eave: what was seen in flight counts as hiding the gutter from here
    # on. Those frames are not lined up as the scans are, and nearer in, the gutter's own
    # points stand in its way: of 602 level photos with nothing in front of the gutter
    # (kept flights, 2026-12-05 to 20), 56 looked blocked by them, 5 by those this far out.
    side_front: float = 0.5


@dataclass(frozen=True)
class AboveConfig:
    """
    Viewpoints for photos from above with the gimbal camera (OBSTACLE_AVOIDANCE.md L1, level 0).

    Out from the gutter and up from its lip, nearest and lowest first. The camera
    must look at least min_down_deg down into the gutter: over a lip 0.13 m above
    a bottom 0.16 m wide, the bottom shows from 39 deg for the strip along the
    house, 58 deg for half of it (docs/PLAN.md M4). Low and near is not free: the
    house's margin is an upright cylinder of 2 m round every cell of the roof
    seen, raised 2 m, so a viewpoint 1 m out needs to be 2.7 to 3.2 m above the
    lip (28 to 42 deg roofs). 从上方拍照的视点：由近到低依次尝试，相机向下看水槽至少
    min_down_deg 度。房屋的余量是每个屋面格子外扩 2 米、加高 2 米的竖直圆柱，离水槽 1 米时
    要比外沿高 2.7 到 3.2 米。
    """

    outs: Tuple[float, ...] = (0.7, 1.0, 1.4, 2.0)       # m out from the gutter
    aboves: Tuple[float, ...] = (2.7, 3.2, 3.7, 4.2, 4.7)    # m above the lip
    # Straight out from the segment's middle only. Shifted 0.8 m along the eave,
    # 1 m out, the camera faced the middle 40 to 60 deg off square: in Gazebo
    # (two_storey_below_lip) the gutter ran across the picture diagonally, a hip
    # corner and the wall below it came in and were taken for debris, ends of
    # segments fell out of the part judged, and one view held mostly roof.
    # 只取段中点的正外方。沿屋檐偏 0.8 米、离水槽 1 米时，相机朝段中点看要偏 40 到 60 度：
    # Gazebo 中水槽斜穿画面，四坡屋顶的转角和下面的墙进了画面并被当成杂物，段的两端出了
    # 判断范围，有一张几乎只有屋面。
    shifts: Tuple[float, ...] = (0.0,)                    # m along the eave
    min_down_deg: float = 60.0
    aim_below: float = 0.05                              # m: aim at the channel, below the lip
    # Where none of those is free, nearly straight above the gutter and higher, lowest
    # first. On the owner's narrow lot (offline, 2026-12-09) a long gutter's lot line is
    # 0.55 m past it as measured, so every viewpoint 0.7 m out is off the lot; on the
    # other side, a chimney on the neighbour's roof 3 to 4.6 m away (in the site prior
    # with the trees, its margin 3 m and the prior's error 1.6 m) closes everything below
    # 7.3 m above the lip. Not straight above: which side of the gutter the viewpoint
    # is on tells the photo's crop which way is out (gutter_task._outward). At 7.7 m the
    # camera sees 5.5 mm a pixel, the channel's bottom about 30 pixels across.
    # 上面这些都不可用时，几乎在水槽正上方、或更高处，由低到高。业主的窄地块上（离线），
    # 一条长边的水槽外 0.55 米（按测量）就是地块界线，外移 0.7 米的视点都在地块之外；
    # 另一边，邻居屋顶上的烟囱在 3 到 4.6 米外（先验里和树归在一起，余量 3 米，加上先验
    # 1.6 米的误差），屋檐上方 7.3 米以下全被挡住。不取正上方：视点在水槽哪一侧，照片
    # 裁剪就以哪一侧为外（gutter_task._outward）。7.7 米处相机每像素 5.5 毫米，槽底约 30 像素宽。
    near_outs: Tuple[float, ...] = (0.2, 0.45)           # m out from the gutter
    higher: Tuple[float, ...] = (5.2, 5.7, 6.2, 6.7, 7.2, 7.7)   # m above the lip
    # From beside a stretch (beside_viewpoints) also higher. Measured on 2026-12-19 on
    # photos rendered of two_storey_below_lip, judged as in flight: at 3.2, 7.7 and 10.5 m
    # (7.5 mm a pixel) all 125 right, square on or from as far along as the picture
    # reaches, debris of 0.3 m on the channel's bottom among them. At 13.5 m (9.7 mm) no
    # debris was missed in 56 answers, but a shadow on the ground beside the lip was
    # taken for silt in 3 of 84: for where nothing nearer is free, a crown's margin over
    # all of a gutter, better than not inspected. No tree stood there: a tree's shadow in
    # the channel is taken for silt from any height, the more often the higher
    # (OBSTACLE_AVOIDANCE.md, L1).
    farther: Tuple[float, ...] = tuple(8.2 + 0.5 * k for k in range(12))   # m above the lip
    beside_step: float = 0.5        # m between the places along the eave tried
    in_picture: float = 0.9         # of the picture's half width, for the stretch's far end
    beside_least: float = 0.5       # m: a photo of less than this is not flown for
    beside_grain: float = 0.25      # m between the points of a stretch tried


def above_viewpoint(planner: 'Planner', mid: Tuple[float, float], height: float,
                    outward: Tuple[float, float], surfaces: Sequence[HeightField],
                    cfg: AboveConfig = AboveConfig()) -> Optional[Tuple[Point3, float]]:
    """
    Find a viewpoint from above for a gutter segment: (viewpoint, gimbal pitch in degrees).

    The first, nearest and lowest, free of every no-fly zone and with nothing seen
    in the way, from which the gimbal camera looks at least min_down_deg down at
    the segment's middle; the pitch aims it there (negative: down). None if none.
    Where none of cfg.outs and cfg.aboves is, the first of cfg.near_outs and
    cfg.higher too, lowest first. 返回从上方拍某段水槽的视点和云台俯仰角（向下为负）；
    没有可用视点时返回 None。outs 与 aboves 都不行时，再加上 near_outs 与 higher，由低到高。
    """
    along = (-outward[1], outward[0])
    target = (mid[0], mid[1], height - cfg.aim_below)
    tried = [(out, up) for out in cfg.outs for up in cfg.aboves]
    more = [(out, up) for up in cfg.aboves + cfg.higher for out in cfg.near_outs + cfg.outs
            if (out, up) not in tried]
    for out, up in tried + more:
        down = math.degrees(math.atan2(up + GIMBAL_ABOVE_BODY + cfg.aim_below, out))
        if down < cfg.min_down_deg:
            continue
        for sh in cfg.shifts:
            vp = (round(mid[0] + outward[0] * out + along[0] * sh, 2),
                  round(mid[1] + outward[1] * out + along[1] * sh, 2),
                  round(height + up, 2))
            if not planner.free(vp):
                continue
            cam = (vp[0], vp[1], vp[2] + GIMBAL_ABOVE_BODY)
            if not line_of_sight(cam, target, surfaces):
                continue
            pitch = -math.degrees(math.atan2(cam[2] - target[2], math.hypot(
                target[0] - cam[0], target[1] - cam[1])))
            return vp, round(pitch, 1)
    return None


def beside_viewpoints(planner: 'Planner', eave: 'Eave', spans: Sequence[Tuple[float, float]],
                      surfaces: Sequence[HeightField], longest: float,
                      cfg: AboveConfig = AboveConfig()
                      ) -> List[Tuple[Tuple[float, float], Point3, float, Tuple[float, float]]]:
    """
    Cover what it can of an eave's spans, (from, to) in m along it, from beside them.

    For where no viewpoint straight out from a segment's middle is free: one further
    along the eave, still facing the house squarely, so that the gutter runs level across
    the picture as from straight out, only not in its middle. Looking along a channel hides
    none of its bottom; looking across it does, so min_down_deg holds across only. On
    tree_corner in Gazebo (2026-12-19) a spruce's margin closed the air over the west
    gutter's first 5 m, and once, the neighbour's wall joined to the crown, over 10 m of
    it; from beside, 1 m and 4 m of it stay out of reach.

    The places every beside_step along the eave, at each height the first free of
    cfg.outs and cfg.near_outs, show the points of the spans that lie in the picture
    and that nothing seen hides. Photos are added one at a time: from the lowest height
    that shows a whole part (a span in equal parts no longer than longest), else from
    where most of one shows, until none shows beside_least more. Returns
    [((from, to), viewpoint, gimbal pitch, point to face)] in order along the eave.
    """
    from wukong_perception.geometry import RGB_GIMBAL
    if eave.length < 1e-6:
        return []
    o, half = eave.outward, RGB_GIMBAL.cx / RGB_GIMBAL.fx * cfg.in_picture
    ups = [round(up, 2) for up in cfg.aboves + cfg.higher + cfg.farther]

    def lens_up(up: float) -> float:
        return up + GIMBAL_ABOVE_BODY + cfg.aim_below

    def at(s: float, out: float) -> Tuple[float, float]:
        n, e = eave.point(s / eave.length)
        return n + o[0] * out, e + o[1] * out
    stands: Dict[Tuple[float, int], Optional[Point3]] = {}
    sights: Dict[Tuple[float, int, float], bool] = {}

    def stand(up: float, k: int) -> Optional[Point3]:
        if (up, k) not in stands:
            stands[up, k] = next(
                (vp for vp in ((round(n, 2), round(e, 2), round(eave.height + up, 2))
                               for out in cfg.outs + cfg.near_outs
                               if math.degrees(math.atan2(lens_up(up), out)) >= cfg.min_down_deg
                               for n, e in [at(k * cfg.beside_step, out)])
                 if planner.free(vp)), None)
        return stands[up, k]

    def shows(up: float, k: int, x: float) -> bool:
        if (up, k, x) not in sights:
            vp = stand(up, k)
            sights[up, k, x] = line_of_sight(
                (vp[0], vp[1], vp[2] + GIMBAL_ABOVE_BODY),
                (*at(x, 0.0), eave.height - cfg.aim_below), surfaces)
        return sights[up, k, x]

    def part(up: float, k: int, x0: float, x1: float, size: float
             ) -> Optional[Tuple[float, float]]:
        """Return the stretch of the span x0..x1, no longer than size, shown from there."""
        s, reach = k * cfg.beside_step, half * lens_up(up)
        a, b = max(x0, s - reach), min(x1, s + reach)
        if b - a < cfg.beside_least or stand(up, k) is None:
            return None
        m = max(1, int(math.ceil((b - a) / cfg.beside_grain - 1e-6)))
        xs = [round(a + (b - a) * i / m, 3) for i in range(m + 1)]
        best: Optional[Tuple[float, float]] = None
        first: Optional[float] = None
        for i, x in enumerate(xs):
            if shows(up, k, x):
                first = x if first is None else first
                if best is None or x - first > best[1] - best[0]:
                    best = (first, x)
            else:
                first = None
        if best is None or best[1] - best[0] < cfg.beside_least:
            return None
        # What is left of a span shorter than the points are apart is not left.
        best = (x0 if best[0] - x0 < cfg.beside_grain else best[0],
                x1 if x1 - best[1] < cfg.beside_grain else best[1])
        if best[1] - best[0] > size:
            # From the span's end where it shows it: what is left stays in one piece.
            best = ((best[1] - size, best[1]) if best[1] >= x1 - 1e-3 and best[0] > x0 + 1e-3
                    else (best[0], best[0] + size))
        return best

    left = [(x0, x1) for x0, x1 in spans if x1 - x0 > 1e-6]
    out = []
    while True:
        top: Optional[tuple] = None
        for up in ups:
            for x0, x1 in left:
                size = (x1 - x0) / max(1, math.ceil((x1 - x0) / longest - 1e-6))
                reach = half * lens_up(up)
                for k in range(int(math.floor((x0 - reach) / cfg.beside_step)),
                               int(math.ceil((x1 + reach) / cfg.beside_step)) + 1):
                    p = part(up, k, x0, x1, size)
                    if p is None:
                        continue
                    aside = abs(k * cfg.beside_step - (p[0] + p[1]) / 2)
                    worth = (round(p[1] - p[0], 2), -up, -round(aside, 2))
                    if top is None or worth > top[0]:
                        top = (worth, p, up, k, (x0, x1), size)
            if top is not None and top[1][1] - top[1][0] >= top[5] - 1e-3:
                break
        if top is None:
            break
        _, (a, b), up, k, span, _ = top
        vp, foot = stand(up, k), at(k * cfg.beside_step, 0.0)
        pitch = -math.degrees(math.atan2(lens_up(up), math.dist(vp[:2], foot)))
        # Well inside the house: from 0.2 m out, a few cm off would turn the drone.
        out.append(((a, b), vp, round(pitch, 1), at(k * cfg.beside_step, -3.0)))
        left = [s for s in left if s != span] + [
            s for s in ((span[0], a), (b, span[1])) if s[1] - s[0] > 1e-3]
    return sorted(out)


def line_of_sight(cam: Point3, target: Point3, surfaces: Sequence[HeightField],
                  stop_short: float = 0.6, step: float = 0.2) -> bool:
    """Return True if nothing seen in the survey blocks the view from cam to target."""
    d = math.dist(cam, target)
    n = int((d - stop_short) / step)
    for i in range(1, n + 1):
        t = i * step / d
        p = tuple(cam[k] + (target[k] - cam[k]) * t for k in range(3))
        for hf in surfaces:
            h = hf.height_at(p[0], p[1])
            if h is not None and p[2] <= h:
                return False
    return True


def choose_viewpoint(planner: Planner, mid: Tuple[float, float], height: float,
                     outward: Tuple[float, float], surfaces: Sequence[HeightField],
                     cfg: ViewConfig = ViewConfig(),
                     shows: Optional[Callable[[Point3], bool]] = None) -> Optional[Point3]:
    """
    Find the first workable viewpoint for a gutter segment, nearest and lowest first.

    Workable: free of every no-fly zone, the gutter less than max_down_deg below
    the camera's level view, and nothing in the way; and shows(viewpoint), if given
    (points_shown). 视点可用的条件：不在禁飞区内，
    水槽在相机水平视线下方不超过 max_down_deg，中间没有遮挡。
    """
    along = (-outward[1], outward[0])
    target = (mid[0], mid[1], height + 0.05)
    for s in cfg.standoffs:
        for a in cfg.aboves:
            if math.degrees(math.atan2(a + CAMERA_ABOVE_BODY, s)) > cfg.max_down_deg:
                continue
            for sh in cfg.shifts:
                vp = (round(mid[0] + outward[0] * s + along[0] * sh, 2),
                      round(mid[1] + outward[1] * s + along[1] * sh, 2),
                      round(height + a, 2))
                if not planner.free(vp):
                    continue
                cam = (vp[0], vp[1], vp[2] + CAMERA_ABOVE_BODY)
                if line_of_sight(cam, target, surfaces) and (shows is None or shows(vp)):
                    return vp
    return None


def shows_others(vp: Point3, a: Tuple[float, float], b: Tuple[float, float], height: float,
                 others: np.ndarray, behind: float = 1.0, slack: float = 0.45) -> bool:
    """
    Return whether the judged part of a photo of a -> b from vp would hold any of others.

    The part judged is the segment's crop (gutter_task.crop_box), taken facing
    the segment's middle as the photo is. others: points of the other buildings
    (north, east, altitude); those further than the segment's far end by more
    than behind lie past the house and are hidden by it. Each point is also
    taken slack higher and lower: the altitude estimate is up to ~0.45 m off in
    Gazebo, and a gutter nearer than ours moves in the picture more than ours
    does. The judge is told to judge the gutter right in front: one nearer in
    the crop is the one judged. A segment out of the picture shows nothing
    worth the flight: True.
    """
    from wukong_perception.geometry import project, RGB_X500_DEPTH
    from .gutter_task import crop_box
    from .inspection import PhotoTarget
    mid = ((a[0] + b[0]) / 2, (a[1] + b[1]) / 2)
    pose = (vp[0], vp[1], vp[2], math.atan2(mid[1] - vp[1], mid[0] - vp[0]))
    found = crop_box(PhotoTarget('', '', 1, 1, a, b, height, vp), pose)
    if found is None:
        return True
    (left, top, right, bottom), _ = found
    ends = project(np.array([[*a, height], [*b, height]]), RGB_X500_DEPTH, pose)
    pts = np.asarray(others, dtype=float)
    uvd = project(np.vstack([pts + (0.0, 0.0, dz) for dz in (-slack, 0.0, slack)]),
                  RGB_X500_DEPTH, pose)
    near = (uvd[:, 2] > 0.5) & (uvd[:, 2] <= ends[:, 2].max() + behind)
    inside = ((uvd[:, 0] >= left) & (uvd[:, 0] <= right)
              & (uvd[:, 1] >= top) & (uvd[:, 1] <= bottom))
    return bool((near & inside).any())


class PointSight:
    """
    What the points seen hide: a ray is blocked where it crosses a voxel holding one.

    For the side view. A height map stands everything seen from the ground up
    to its top: right for a roof, but under a crown it hides what the gaps
    between branches show. On tree_corner it hid the south eave's west end from
    every viewpoint clear of the trees; the scene's branches hide little of it.
    Space without a point is transparent, unknown included: a viewpoint is
    given up only for what clearly hides the gutter (OBSTACLE_AVOIDANCE.md, L1).
    """

    def __init__(self, points: np.ndarray, res: float = 0.25) -> None:
        self.res = res
        idx = np.floor(np.asarray(points, dtype=float)[:, :3] / res).astype(np.int64)
        self.low = idx.min(axis=0)
        self.grid = np.zeros(tuple(idx.max(axis=0) - self.low + 1), dtype=bool)
        self.grid[tuple((idx - self.low).T)] = True

    def plus(self, points: np.ndarray) -> 'PointSight':
        """Return what these points and the given ones hide."""
        if not len(points):
            return self
        own = (np.argwhere(self.grid) + self.low + 0.5) * self.res
        return PointSight(np.vstack([own, np.asarray(points, dtype=float)[:, :3]]), self.res)

    def clear(self, cam: Point3, target: Point3, stop_short: float = 0.3,
              over: float = 0.3, step: float = 0.1) -> bool:
        """
        Return True if no point seen lies on the way from cam to target.

        Over the last stop_short the way is looked at `over` higher: the gutter's own
        points are there, but none of the house that much above it. Until 2026-12-20
        the last 0.6 m was not looked at, and a conifer 0.9 m wide standing against
        tree_corner's south gutter hid nothing: in three flights in Gazebo the 0.5 to
        0.9 m of gutter behind it was photographed from the side all the same, and the
        pictures showed the tree.
        """
        d = math.dist(cam, target)
        s = np.arange(1, int(d / step + 1e-6) + 1) * step
        c = np.array(cam, dtype=float)
        p = c + (np.array(target, dtype=float) - c) * (s[:, None] / d)
        p[s > d - stop_short + 1e-6, 2] += over
        idx = np.floor(p / self.res).astype(np.int64) - self.low
        inside = np.all((idx >= 0) & (idx < self.grid.shape), axis=1)
        return not self.grid[tuple(idx[inside].T)].any()


def points_shown(vp: Point3, a: Tuple[float, float], b: Tuple[float, float], height: float,
                 sight: PointSight, cfg: ViewConfig = ViewConfig()) -> Tuple[bool, ...]:
    """Return which of the points evenly from a to b the level camera at vp sees."""
    k = max(2, cfg.side_points, math.ceil(math.dist(a, b) / cfg.side_step) + 1)
    cam = (vp[0], vp[1], vp[2] + CAMERA_ABOVE_BODY)
    return tuple(sight.clear(cam, (a[0] + (b[0] - a[0]) * i / (k - 1),
                                   a[1] + (b[1] - a[1]) * i / (k - 1), height + 0.05))
                 for i in range(k))


def worth_it(shown: Sequence[bool], a: Tuple[float, float], b: Tuple[float, float],
             cfg: ViewConfig = ViewConfig()) -> bool:
    """Return whether a side photo that shows these of the points from a to b is worth flying."""
    if all(shown):
        return True
    longest = run = 0
    for seen in shown:
        run = run + 1 if seen else 0
        longest = max(longest, run)
    return (sum(shown) >= cfg.side_seen * len(shown)
            and (longest - 1) / (len(shown) - 1) * math.dist(a, b) >= cfg.side_least)


def side_viewpoint(planner: Planner, a: Tuple[float, float], b: Tuple[float, float],
                   height: float, outward: Tuple[float, float], sight: PointSight,
                   cfg: ViewConfig = ViewConfig(),
                   seen_free: Optional[Callable[[Point3], bool]] = None,
                   others: Optional[np.ndarray] = None) -> Optional[Point3]:
    """
    Find the viewpoint further along the eave that sees most of the segment a -> b.

    The ladder's next step when choose_viewpoint finds none. Each free
    viewpoint is judged by points from a to b, on the points seen (PointSight);
    of those that show enough (worth_it) the one seeing most is taken, the
    nearest and lowest of equals. seen_free(viewpoint), if given, must
    hold too: a side view goes further from the house, where less was looked
    at, and unknown space is transparent to the prediction and free to the
    planner. On tree_corner one stood in front of the neighbour, whose front
    was never seen, and came 1.8 m from it.

    others: points of the other buildings seen (north, east, altitude). A
    viewpoint whose judged part of the photo would hold any of them is given
    up (shows_others): on tree_corner a view along the 3.5 m gap between the
    houses held the neighbour's gutter, facing ours across it, and it was
    judged as ours. A view may still pass near another building, its gutter
    below the part judged or beside it.
    """
    mid = ((a[0] + b[0]) / 2, (a[1] + b[1]) / 2)
    along = (-outward[1], outward[0])
    best, most = None, 0
    for s in cfg.standoffs:
        for up in cfg.aboves:
            if math.degrees(math.atan2(up + CAMERA_ABOVE_BODY, s)) > cfg.max_down_deg:
                continue
            for sh in cfg.side_shifts:
                vp = (round(mid[0] + outward[0] * s + along[0] * sh, 2),
                      round(mid[1] + outward[1] * s + along[1] * sh, 2),
                      round(height + up, 2))
                if not planner.free(vp) or (seen_free is not None and not seen_free(vp)):
                    continue
                shown = points_shown(vp, a, b, height, sight, cfg)
                if sum(shown) <= most or not worth_it(shown, a, b, cfg):
                    continue
                if others is not None and len(others) and shows_others(vp, a, b, height, others):
                    continue
                best, most = vp, sum(shown)
    return best
