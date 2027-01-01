# Copyright 2026 Yue Zhang
# SPDX-License-Identifier: Apache-2.0
"""
The skill library and the pre-flight check of a plan.

A plan is a list of skills. Whoever writes it (a person, a config file or a
large model), it must pass check_plan() before the vehicle arms. The check is
pure geometry: limits on altitude and distance, and no-fly boxes around known
obstacles. It never trusts the author.
技能库和飞行前的计划检查。无论计划是谁写的（人、配置文件或大模型），解锁前都必须
通过 check_plan()。检查只依赖几何：高度、距离限制和已知障碍物周围的禁飞区。

North and east are in metres, either relative to the takeoff point (the
default) or in PX4's local frame (origin where PX4 started, used with a map).
Altitude is always metres above the takeoff point, up positive.
北、东（米）可以相对起飞点（默认），也可以用 PX4 本地坐标系（配合地图使用）。
高度始终是相对起飞点的米数，向上为正。
"""

from dataclasses import dataclass, field
import math
from typing import Callable, Dict, List, Optional, Sequence, Tuple, Union


@dataclass(frozen=True)
class Takeoff:
    """Climb straight up above the takeoff point. Must be the first skill."""

    altitude: float


@dataclass(frozen=True)
class GoTo:
    """Fly in a straight line to a point; optionally turn to face another point."""

    north: float
    east: float
    altitude: float
    # Face this (north, east) point on arrival, e.g. the part of a house to
    # photograph. None keeps the current heading. 到达后朝向该点，None 保持航向。
    look_at: Optional[Tuple[float, float]] = None


@dataclass(frozen=True)
class Hover:
    """Hold position for a number of seconds."""

    seconds: float


@dataclass(frozen=True)
class TakePhoto:
    """
    Settle, then take one photo with the forward camera, or with the gimbal camera.

    gimbal_pitch: None for the fixed forward camera. A number, in degrees below
    the horizon as negative (-90 straight down), for the gimbal camera of sensor
    class A+D: the gimbal is turned there first, and the photo waits until it is
    measured there. 为 None 时用固定的前视相机；给出角度（向下为负，-90 为正下方）时用
    A+D 类的云台相机：先把云台转到该角度，实测到位后再拍。

    steady: wait as for a depth scan (heading within a degree, still for a
    second). For photos whose pixels are mapped back onto the world with the
    recorded pose (the ruler on the house overview): the frame arrives a few
    hundred ms after the request, and a drone still turning made the drawn
    ruler miss the house by ~9 degrees. 等到像深度扫描一样稳定再拍：照片要用记录的
    位姿反投影时（全景照上的刻度尺）使用。照片比请求晚几百毫秒到达，飞机还在转动时，
    刻度尺曾与画面偏差约 9 度。
    """

    label: str
    steady: bool = False
    gimbal_pitch: Optional[float] = None


@dataclass(frozen=True)
class ReturnHome:
    """Fly back above the takeoff point at the current altitude, then land."""


@dataclass(frozen=True)
class Land:
    """Land where the vehicle is."""


@dataclass(frozen=True)
class Scan:
    """Settle, then capture one depth frame (for perception, not for people)."""

    label: str


@dataclass(frozen=True)
class Decide:
    """
    Hold position while the mission layer works out the next skills.

    Typically after scanning: perception turns the scans into geometry, and
    the next skills are computed from it. They are inserted after this skill
    only if the rest of the plan, from here, passes check_plan(); otherwise
    the mission goes on with the skills that were already planned.
    悬停等待任务层根据感知结果给出后续技能；只有通过检查才插入，否则按原计划继续。
    """

    label: str


Skill = Union[Takeoff, GoTo, Hover, TakePhoto, Scan, Decide, ReturnHome, Land]
TERMINAL = (ReturnHome, Land)


@dataclass(frozen=True)
class Box:
    """An axis-aligned no-fly box: north/east extents and a top height, from the ground up."""

    north_min: float
    north_max: float
    east_min: float
    east_max: float
    top: float
    name: str = ''
    margin: Optional[float] = None   # m, its own margin; None: Limits.margin

    def inflated(self, margin: float) -> 'Box':
        return Box(self.north_min - margin, self.north_max + margin,
                   self.east_min - margin, self.east_max + margin,
                   self.top + margin, self.name)

    def contains(self, north: float, east: float, altitude: float) -> bool:
        return (self.north_min <= north <= self.north_max
                and self.east_min <= east <= self.east_max
                and altitude <= self.top)

    def depth(self, north: float, east: float, altitude: float, limit: float) -> float:
        """Return how far inside the point is, sideways or below the top; 0 outside, <= limit."""
        if not self.contains(north, east, altitude):
            return 0.0
        return min(limit, north - self.north_min, self.north_max - north,
                   east - self.east_min, self.east_max - east, self.top - altitude)


@dataclass(frozen=True)
class RotatedBox:
    """
    A no-fly box turned to any heading, e.g. a house that is not aligned north.

    length runs along bearing_deg (compass: 0 north, 90 east), width across it.
    length 沿 bearing_deg 方向（罗盘方位），width 与之垂直。
    """

    center: Tuple[float, float]     # (north, east)
    length: float
    width: float
    bearing_deg: float
    top: float
    name: str = ''
    margin: Optional[float] = None   # m, its own margin; None: Limits.margin

    def inflated(self, margin: float) -> 'RotatedBox':
        return RotatedBox(self.center, self.length + 2 * margin, self.width + 2 * margin,
                          self.bearing_deg, self.top + margin, self.name)

    def contains(self, north: float, east: float, altitude: float) -> bool:
        if altitude > self.top:
            return False
        b = math.radians(self.bearing_deg)
        dn, de = north - self.center[0], east - self.center[1]
        along = dn * math.cos(b) + de * math.sin(b)
        across = -dn * math.sin(b) + de * math.cos(b)
        return abs(along) <= self.length / 2 and abs(across) <= self.width / 2

    def depth(self, north: float, east: float, altitude: float, limit: float) -> float:
        """Return how far inside the point is, sideways or below the top; 0 outside, <= limit."""
        if not self.contains(north, east, altitude):
            return 0.0
        b = math.radians(self.bearing_deg)
        dn, de = north - self.center[0], east - self.center[1]
        along = dn * math.cos(b) + de * math.sin(b)
        across = -dn * math.sin(b) + de * math.cos(b)
        return min(limit, self.length / 2 - abs(along), self.width / 2 - abs(across),
                   self.top - altitude)


@dataclass(frozen=True)
class Cylinder:
    """A round no-fly zone: everything within radius of center, up to top."""

    center: Tuple[float, float]     # (north, east)
    radius: float
    top: float
    name: str = ''
    margin: Optional[float] = None   # m, its own margin; None: Limits.margin

    def inflated(self, margin: float) -> 'Cylinder':
        return Cylinder(self.center, self.radius + margin, self.top + margin, self.name)

    def contains(self, north: float, east: float, altitude: float) -> bool:
        return (altitude <= self.top
                and math.hypot(north - self.center[0], east - self.center[1]) <= self.radius)

    def depth(self, north: float, east: float, altitude: float, limit: float) -> float:
        """Return how far inside the point is, sideways or below the top; 0 outside, <= limit."""
        if not self.contains(north, east, altitude):
            return 0.0
        r = math.hypot(north - self.center[0], east - self.center[1])
        return min(limit, self.radius - r, self.top - altitude)


class HeightField:
    """
    Everything seen above the ground, as a grid of heights: a no-fly zone of any shape.

    cells maps (i, j) -> top height; cell (i, j) covers north origin[0] + i*res
    .. + res, east likewise. Heights are in the plan's altitude frame. Built by
    perception from the survey points (houses, neighbours, trees alike); plain
    Python so the flight layer needs no numpy.
    把地面以上看到的一切表示为高度栅格，作为任意形状的禁飞区（房屋、邻居、树木都一样）。
    """

    def __init__(self, origin: Tuple[float, float], res: float,
                 cells: Dict[Tuple[int, int], float], name: str = 'surroundings',
                 margin: Optional[float] = None, prior: bool = False) -> None:
        self.origin = (float(origin[0]), float(origin[1]))
        self.res = float(res)
        self.cells = dict(cells)
        self.name = name
        self.margin = margin            # m, its own margin; None: Limits.margin
        # Known before the flight (a site prior), not measured in it: a leg along what
        # the vehicle has flown is not held to it (check_plan, flown).
        # 飞行前就知道的（场地先验），不是飞行中测到的：沿已飞过路线的一段不按它检查。
        self.prior = prior
        self._inflated: Dict[float, 'HeightField'] = {}
        self._within: Dict[float, 'Within'] = {}
        self._parts: Dict[tuple, Optional['HeightField']] = {}

    @property
    def top(self) -> float:
        return max(self.cells.values()) if self.cells else 0.0

    def cell(self, north: float, east: float) -> Tuple[int, int]:
        return (int(math.floor((north - self.origin[0]) / self.res)),
                int(math.floor((east - self.origin[1]) / self.res)))

    def height_at(self, north: float, east: float) -> Optional[float]:
        return self.cells.get(self.cell(north, east))

    def contains(self, north: float, east: float, altitude: float) -> bool:
        h = self.cells.get(self.cell(north, east))
        return h is not None and altitude <= h

    def depth(self, north: float, east: float, altitude: float, limit: float) -> float:
        """
        Return how far inside the point is, sideways or below the top; 0 outside, <= limit.

        Sideways: to the nearest cell lower than the point, or not in the field.
        横向：到最近一个比该点低、或不在栅格中的格子。
        """
        if not self.contains(north, east, altitude):
            return 0.0
        best = min(limit, self.cells[self.cell(north, east)] - altitude)
        i0, j0 = self.cell(north, east)
        reach = int(math.ceil(best / self.res)) + 1
        for di in range(-reach, reach + 1):
            for dj in range(-reach, reach + 1):
                h = self.cells.get((i0 + di, j0 + dj))
                if h is not None and altitude <= h:
                    continue
                n0 = self.origin[0] + (i0 + di) * self.res
                e0 = self.origin[1] + (j0 + dj) * self.res
                best = min(best, math.hypot(max(n0 - north, 0.0, north - n0 - self.res),
                                            max(e0 - east, 0.0, east - e0 - self.res)))
        return best

    def inflated(self, margin: float) -> 'HeightField':
        """Grow by margin sideways (a disk) and upwards. Cached per margin."""
        key = round(margin, 3)
        if key in self._inflated:
            return self._inflated[key]
        # A cell is blocked if any point of it is within margin of a blocked
        # cell: reach = margin plus one cell diagonal, to stay conservative.
        k = int(math.ceil(margin / self.res + math.sqrt(2)))
        offsets = [(di, dj) for di in range(-k, k + 1) for dj in range(-k, k + 1)
                   if max(0.0, math.hypot(di, dj) - math.sqrt(2)) * self.res <= margin]
        out: Dict[Tuple[int, int], float] = {}
        for (i, j), h in self.cells.items():
            t = h + margin
            for di, dj in offsets:
                c = (i + di, j + dj)
                if out.get(c, -math.inf) < t:
                    out[c] = t
        hf = HeightField(self.origin, self.res, out, self.name, prior=self.prior)
        self._inflated[key] = hf
        return hf

    def within(self, margin: float) -> 'Within':
        """Grow by margin, tested exactly (Within): what check_plan holds a plan to. Cached."""
        key = round(margin, 3)
        if key not in self._within:
            self._within[key] = Within(self, margin)
        return self._within[key]

    def part_near(self, centre: Tuple[float, float], radius: float) -> Optional['HeightField']:
        """Return the cells any point of which is within radius of centre; None if none. Cached."""
        key = (round(centre[0], 3), round(centre[1], 3), round(radius, 3))
        if key not in self._parts:
            r, (n0, e0) = self.res, self.origin
            cells = {(i, j): h for (i, j), h in self.cells.items()
                     if math.hypot(max(n0 + i * r - centre[0], 0.0, centre[0] - n0 - (i + 1) * r),
                                   max(e0 + j * r - centre[1], 0.0, centre[1] - e0 - (j + 1) * r))
                     <= radius}
            self._parts[key] = (HeightField(self.origin, r, cells, self.name, self.margin,
                                            self.prior)
                                if cells else None)
        return self._parts[key]


class Within:
    """
    A height field grown by margin sideways (a disk) and upwards, tested exactly.

    HeightField.inflated blocks each cell any point of which is within the margin, so a
    point up to a cell's diagonal further out counts as within it, 0.7 m at 0.5 m cells.
    Planning keeps that slack; the plan check measures. In tree_front_prior a leg of the
    trail home 4.47 m from the prior's crown was refused as within its 3.81 m, and with
    it every way home: the drone landed where it was (2026-12-07). The zone itself still
    reaches the cells next to what was seen (inflated(0)), and so does every margin.
    """

    def __init__(self, field: HeightField, margin: float) -> None:
        self.field, self.margin, self.name = field, float(margin), field.name
        self._grid = field.inflated(margin)       # every point within is in it, and more
        self._body = field.inflated(0.0)          # the zone itself (check_plan)
        r = field.res
        k = int(math.ceil(self.margin / r)) + 1
        near = sorted((math.hypot(max(0, abs(di) - 1), max(0, abs(dj) - 1)) * r, di, dj)
                      for di in range(-k, k + 1) for dj in range(-k, k + 1))
        self._offsets = [(di, dj) for d, di, dj in near if d <= self.margin]

    def contains(self, north: float, east: float, altitude: float) -> bool:
        if not self._grid.contains(north, east, altitude):
            return False
        if self._body.contains(north, east, altitude):
            return True
        f, m, r = self.field, self.margin, self.field.res
        i0, j0 = f.cell(north, east)
        for di, dj in self._offsets:                # nearest cells first
            h = f.cells.get((i0 + di, j0 + dj))
            if h is None or altitude > h + m:
                continue
            n0 = f.origin[0] + (i0 + di) * r
            e0 = f.origin[1] + (j0 + dj) * r
            if math.hypot(max(n0 - north, 0.0, north - n0 - r),
                          max(e0 - east, 0.0, east - e0 - r)) <= m:
                return True
        return False


NoFly = Union[Box, RotatedBox, Cylinder, HeightField]


@dataclass(frozen=True)
class Limits:
    min_altitude: float = 1.5        # m, lowest allowed except while landing
    max_altitude: float = 30.0       # m
    # m, the takeoff itself; a climb after it is a leg. The flight waits at this height until
    # it has measured its drain (Mission._unmeasured), and comes down from it at 0.4 m/s: from
    # 20 m the shortest battery there is lands with 29%, from 30 m with 4%.
    max_takeoff: float = 20.0
    max_distance: float = 50.0       # m, horizontal, from the takeoff point
    max_hover: float = 60.0          # s, per Hover skill
    max_skills: int = 40
    no_fly: Tuple[NoFly, ...] = ()
    margin: float = 2.0              # m, kept from every no-fly zone without its own
    # m, kept from what is seen and not taken for a building: a tree, a pole, what
    # cannot be told (docs/OBSTACLE_AVOIDANCE.md, section 7, decision 2: provisional).
    # Perception gives such zones this margin of their own.
    tree_margin: float = 3.0
    sample_step: float = 0.25        # m, resolution of the path check
    # The owner's lot, as (north, east) corners in order, when the map gives it:
    # every leg stays over it. Neighbours' lots are crossed only in an emergency, which
    # is not planned (docs/PLAN.md M4, "Landing"). Empty: no lot given.
    # 业主的地块（按顺序的北、东角点），地图给出时每一段航线都不离开它；只有紧急情况才越过
    # 邻居的地块，那不在规划之内。为空时表示没有给出地块。
    lot: Tuple[Tuple[float, float], ...] = ()
    # The open column above the takeoff point that the operator confirms clear
    # (docs/OBSTACLE_AVOIDANCE.md, L0): its radius (0: none), and how far the
    # drone's body reaches round its position. Where that body stays inside the
    # column, a zone counts only by its part inside the column: what stands
    # outside is the column's edge away, at least the body's reach, and the
    # operator's look holds the column clear, which a margin reaching in from a
    # crown beside a driveway would otherwise close. 操作员确认开阔的起飞竖直通道：
    # 半径（0 表示没有）和机体在其位置周围占据的范围。机体整个在通道内时，禁飞区只按它
    # 在通道内的部分计算：通道外的东西至少隔着机体的范围，通道本身由操作员确认是空的；
    # 否则车道旁树冠的余量会把通道封住。
    column_radius: float = 0.0
    column_body: float = 0.0


def in_column(limits: Limits, home: Tuple[float, float], p: Sequence[float]) -> bool:
    """Return whether the drone's body at p is wholly inside the open column above home."""
    return (limits.column_radius > 0.0
            and math.hypot(p[0] - home[0], p[1] - home[1])
            <= limits.column_radius - limits.column_body + 1e-9)


def column_crossing(limits: Limits, home: Tuple[float, float], a: Sequence[float],
                    b: Sequence[float]) -> Tuple[float, float, float]:
    """
    Return where the leg a -> b crosses the edge of where the body is wholly in the column.

    One of a and b must be in it (in_column) and the other not: the column is round and
    upright, so the leg crosses its edge once. 一端在通道内、一端在外的一段与边界只交一次。
    """
    rho = limits.column_radius - limits.column_body
    fn, fe = a[0] - home[0], a[1] - home[1]
    dn, de = b[0] - a[0], b[1] - a[1]
    qa = dn * dn + de * de
    qb = fn * dn + fe * de
    qc = fn * fn + fe * fe - rho * rho
    root = math.sqrt(max(0.0, qb * qb - qa * qc))
    # Out of it the far root, into it the near one. 出通道取远根，进通道取近根。
    t = (-qb + root) / qa if qc <= 0.0 else (-qb - root) / qa
    t = min(1.0, max(0.0, t))
    return tuple(float(a[k] + (b[k] - a[k]) * t) for k in range(3))


def column_part(zone: 'NoFly', centre: Tuple[float, float], radius: float) -> Optional['NoFly']:
    """
    Return the part of zone inside the upright column of radius round centre; None if none.

    A height field keeps its cells reaching a cell's width or more into the column: a
    cell holds what was seen anywhere in it, and what stands just outside the column,
    where the space the operator confirms clear ends, puts cells across its edge. Any
    other zone is kept whole if its footprint, grown square by the radius, takes in the
    centre. 高度栅格保留伸进通道一个格宽以上的格子：格子装的是其中任何地方看到的东西，紧贴
    通道外的东西（操作员确认的空间到此为止）会让格子跨过边缘。其他禁飞区按外扩后是否包含
    中心整体保留或去掉。
    """
    if isinstance(zone, HeightField):
        return zone.part_near(centre, radius - zone.res)
    return zone if zone.inflated(radius).contains(centre[0], centre[1], 0.0) else None


def on_lot(lot: Sequence[Tuple[float, float]], north: float, east: float) -> bool:
    """Return whether (north, east) is over the lot (its edge counts as on it); True if none."""
    if not lot:
        return True
    inside = False
    n = len(lot)
    for i in range(n):
        (n1, e1), (n2, e2) = lot[i], lot[(i + 1) % n]
        # On an edge: on the lot. 在边上算在地块上。
        cross = (n2 - n1) * (east - e1) - (e2 - e1) * (north - n1)
        if (abs(cross) <= 1e-9 * max(1.0, math.hypot(n2 - n1, e2 - e1))
                and min(n1, n2) - 1e-9 <= north <= max(n1, n2) + 1e-9
                and min(e1, e2) - 1e-9 <= east <= max(e1, e2) + 1e-9):
            return True
        if (e1 > east) != (e2 > east):
            at = n1 + (east - e1) * (n2 - n1) / (e2 - e1)
            if north < at:
                inside = not inside
    return inside


def off_lot(lot: Sequence[Tuple[float, float]], north: float, east: float) -> float:
    """Return how far (north, east) is off the lot, m: 0 over it, or with no lot."""
    if on_lot(lot, north, east):
        return 0.0
    best = math.inf
    for i in range(len(lot)):
        (n1, e1), (n2, e2) = lot[i], lot[(i + 1) % len(lot)]
        dn, de = n2 - n1, e2 - e1
        k = ((north - n1) * dn + (east - e1) * de) / max(dn * dn + de * de, 1e-12)
        k = min(1.0, max(0.0, k))
        best = min(best, math.hypot(north - n1 - k * dn, east - e1 - k * de))
    return best


def leaves_lot(a: Sequence[float], b: Sequence[float], lot: Sequence[Tuple[float, float]],
               step: float, allowed: float = 0.0) -> Optional[Tuple[float, float]]:
    """
    Return the first (north, east) of the straight leg a -> b off the lot, or None.

    allowed: how far off the lot a point may be (a plan made in flight may start a little
    off it, the drone having drifted; it must not go further off). 允许离开地块的距离：
    飞行中的计划可能从稍稍偏出地块的地方开始（飞机有漂移），但不能更远。
    """
    if not lot:
        return None
    n = max(1, int(math.ceil(math.dist(a[:2], b[:2]) / step)))
    for i in range(n + 1):
        p = (a[0] + (b[0] - a[0]) * i / n, a[1] + (b[1] - a[1]) * i / n)
        if not on_lot(lot, *p) and off_lot(lot, *p) > allowed:
            return p
    return None


def margin_of(zone: NoFly, limits: Limits) -> float:
    """Return the margin kept from zone: its own if it has one, else the limits' margin."""
    return limits.margin if zone.margin is None else zone.margin


@dataclass
class PlanCheck:
    errors: List[str] = field(default_factory=list)

    @property
    def ok(self) -> bool:
        return not self.errors


# A plan may start within a zone's margin: with a short depth range something can
# be seen only once the drone is there. It must then get out: no leg nearer the
# zone than where it starts, by more than one of these bands of the margin, and
# nothing but moves until out. 计划可以从禁飞区的余量以内开始：有效深度距离短时，
# 有些东西要飞到跟前才看得到。这时必须先出来：每一段都不比起点更靠近（误差不超过余量的
# 一档），出来之前只能移动。
MARGIN_BANDS = 8
# In the zone itself (a height field's reaches up to a cell past what was seen)
# a plan may only back out: no point of any leg deeper in than where the plan
# starts, by more than this (positions are rounded to the centimetre), and no
# plan at all from deeper in than the margin. 在禁飞区本体内（高度栅格的本体比看到的
# 多出至多一个格子）只能退出：任何一段上的任何一点都不比计划起点更深（误差不超过这么多，
# 位置取整到厘米）；比余量还深则不接受任何计划。
DEPTH_TOLERANCE = 0.02
# How near the path flown a leg keeps, all along it, to count as flown again (check_plan,
# flown). A way back along a trail is made of the trail's own points; legs straightened
# over points within 5 cm of their line keep within this.
# 一段航线处处离已飞过的路线不超过这么远，才算重飞（check_plan 的 flown）。沿航迹返回的
# 路线就由航迹本身的点组成；把离直线 5 厘米以内的点拉直后，仍在这个范围以内。
FLOWN_TOLERANCE = 0.1


def along_flown(flown: Sequence[Sequence[float]], a: Sequence[float], b: Sequence[float],
                step: float, tol: float = FLOWN_TOLERANCE) -> bool:
    """
    Return whether every point of the straight leg a -> b is within tol of the path flown.

    flown: the points the vehicle has flown through, in order, straight between them (each
    (north, east, alt)). Sampled every step metres, both ends included.
    flown 是飞机按顺序飞过的点，点与点之间是直线。每隔 step 米取样，含两端。
    """
    lo = [min(a[k], b[k]) - tol for k in range(3)]
    hi = [max(a[k], b[k]) + tol for k in range(3)]
    legs = [(p, q) for p, q in zip(flown, flown[1:])
            if all(min(p[k], q[k]) <= hi[k] and max(p[k], q[k]) >= lo[k] for k in range(3))]
    if not legs:
        return False
    n = max(1, int(math.ceil(math.dist(a[:3], b[:3]) / step)))
    for i in range(n + 1):
        x = tuple(a[k] + (b[k] - a[k]) * i / n for k in range(3))
        if not any(_from_segment(x, p, q) <= tol for p, q in legs):
            return False
    return True


def _from_segment(x: Sequence[float], p: Sequence[float], q: Sequence[float]) -> float:
    """Return the distance from x to the straight segment p -> q (each north, east, alt)."""
    d = [q[k] - p[k] for k in range(3)]
    dd = sum(v * v for v in d)
    along = sum((x[k] - p[k]) * d[k] for k in range(3))
    t = 0.0 if dd < 1e-12 else min(1.0, max(0.0, along / dd))
    return math.dist(x[:3], tuple(p[k] + t * d[k] for k in range(3)))


def _segment_hits(a, b, box: Box, step: float) -> bool:
    """Whether the straight segment a -> b, each (north, east, alt), enters box."""
    n = max(1, int(math.ceil(math.dist(a, b) / step)))
    return any(box.contains(*(a[k] + (b[k] - a[k]) * i / n for k in range(3)))
               for i in range(n + 1))


def _segment_deeper(a, b, zone: NoFly, depth: float, limit: float, step: float) -> bool:
    """Whether any point of the segment a -> b is more than depth inside zone."""
    n = max(1, int(math.ceil(math.dist(a, b) / step)))
    return any(zone.depth(*(a[k] + (b[k] - a[k]) * i / n for k in range(3)), limit) > depth
               for i in range(n + 1))


def check_plan(plan: Sequence[Skill], limits: Limits = Limits(),
               start: Tuple[float, float] = (0.0, 0.0),
               initial: Optional[Tuple[float, float, float]] = None,
               flown: Sequence[Sequence[float]] = (),
               margins_on_flown: bool = False) -> PlanCheck:
    """
    Check a plan before flight. An empty error list means it may fly.

    start is the takeoff point in the plan's frame: (0, 0) when the plan is
    relative to the takeoff point. max_distance is measured from start.
    initial: check the rest of a plan in flight, starting from the vehicle's
    current (north, east, altitude); takeoff is then not allowed.
    start 是起飞点在计划坐标系中的位置。initial 用于飞行中检查剩余计划。

    flown: the points the vehicle has flown through so far, in order (Mission keeps
    them). A leg along them all the way (along_flown) is not held to the zones known
    before the flight (HeightField.prior), only to the rest: what the drone has flown
    through is free of what a prior shows, wherever the prior is placed since. Placed
    again by more of what was measured, the owner's site prior moved a neighbour's
    chimney half a metre and grew its margin by 0.4 m, over a leg flown 4.3 m from it,
    and with it closed the only way home (2026-12-10). What was seen since still counts:
    a corner of a house seen only later is there (2026-11-30, row_end), and no leg may
    enter it. Its margin does not hold against a leg flown: a margin stands for what may
    be there unseen, and where the drone has been, nothing was. On tree_corner the
    neighbour's wall and the house's own, seen in pieces from the side, were taken for
    bare crowns late in the survey; their 4.5 m covered the trail, flown 1.9 m and 3.4 m
    from them, no other way home was seen free, the step was rejected, and the drone
    held, then flew home along that same trail without a photo (Gazebo, 2026-12-15,
    twice in three flights). margins_on_flown: hold such a leg to those margins all the
    same, for a task that looks for another way first (HouseTask._corners_cut).
    flown：飞机到目前为止按顺序飞过的点（由 Mission 记录）。整段都沿着它们的一段航线
    （along_flown）不按飞行前就知道的禁飞区（HeightField.prior）检查，只按其余的检查：
    飞机飞过的地方没有先验里的东西，不论先验后来放到哪里。业主场地的先验按更多测量重新
    放置后，邻居的烟囱移动了半米，余量增加了 0.4 米，盖住了离它 4.3 米飞过的一段，回家的
    唯一路线因此被封（2026-12-10）。之后看到的东西照样算：后来才看到的房屋一角确实在那里
    （2026-11-30，row_end）。
    """
    result = PlanCheck()
    err = result.errors.append
    if not plan:
        err('plan is empty')
        return result
    if len(plan) > limits.max_skills:
        err(f'plan has {len(plan)} skills, the limit is {limits.max_skills}')
    if initial is None and not isinstance(plan[0], Takeoff):
        err('the first skill must be takeoff')
    if not isinstance(plan[-1], TERMINAL):
        err('the last skill must be land or return_home')
    margins = [margin_of(z, limits) for z in limits.no_fly]
    home = (float(start[0]), float(start[1]))
    # Each zone as a whole, and its part inside the open column (None: it stays out),
    # for where the body is wholly inside the column. 每个禁飞区整体，以及它在起飞通道
    # 内的部分（None 表示不进入通道），用于机体整个在通道内的位置。
    zones = {False: list(limits.no_fly)}
    if limits.column_radius > 0.0:
        zones[True] = [column_part(z, home, limits.column_radius) for z in limits.no_fly]

    def grown(z: int, m: float, inner: bool = False):
        """Zone z (its part in the column if inner) grown by m; None if no such part."""
        zone = zones[inner][z]
        if zone is None:
            return None
        if isinstance(zone, HeightField) and m > 0:
            return zone.within(m)
        return zone.inflated(m)

    boxes = {False: [grown(z, m) for z, m in enumerate(margins)]}
    if limits.column_radius > 0.0:
        boxes[True] = [grown(z, m, True) for z, m in enumerate(margins)]
    bands: Dict[Tuple[int, bool], list] = {}
    deepest: Dict[Tuple[int, bool], float] = {}

    def band(z: int, p, inner: bool) -> int:
        """Return which band of zone z's margin p is in: 0 in the zone itself."""
        if (z, inner) not in bands:
            bands[z, inner] = [grown(z, margins[z] * k / MARGIN_BANDS, inner)
                               for k in range(MARGIN_BANDS)]
        return next((k for k, b in enumerate(bands[z, inner]) if b.contains(*p)), MARGIN_BANDS)

    def inside(p) -> bool:
        return in_column(limits, home, p)

    def check_leg(where: str, path: str, p, q, inner: bool, into: bool,
                  again: Callable[[], bool]) -> None:
        """
        Check the leg p -> q against the zones (inner: their parts in the column).

        It may not go nearer a zone than it starts; into the column, than the nearer of
        its ends, as the way home comes down the column. 不能比起点更靠近禁飞区；进通道
        的一段不能比两端中较近的一端更近（回家时沿通道下降）。again: whether the whole
        leg is along the path flown, asked only of a zone known before the flight that it
        fails (flown). again：整段是否沿着已飞过的路线；只在这一段不通过飞行前就知道的
        禁飞区时才问。Asked too of a zone seen since whose margin, not the zone itself,
        the leg fails.
        """
        for z, box in enumerate(boxes[inner]):
            if box is None:
                continue
            name, m = box.name or '?', margins[z]
            found: List[str] = []
            add = found.append

            def level(x) -> int:
                """Return the band of the margin x is in: 0 in the zone, past them outside."""
                return band(z, x, inner) if box.contains(*x) else MARGIN_BANDS + 1

            k = start = level(p)
            if into:
                k = min(start, level(q))
            if k > MARGIN_BANDS:
                if _segment_hits(p, q, box, limits.sample_step):
                    add(f'{path} comes within {m} m of no-fly box {name}')
            elif k > 0:
                if _segment_hits(p, q, bands[z, inner][k - 1], limits.sample_step):
                    add(f'{path} goes nearer no-fly box {name} than it '
                        f'{"starts" if k == start else "ends"}, within its margin')
            elif start > 0:
                add(f'{path} ends in no-fly box {name}')
            else:
                # In the zone itself: only out. Only a plan's start can be in it
                # (from outside, no leg may enter it). 在本体内只能退出；只有计划的
                # 起点可能在本体内（从外面进入的一段都不通过）。
                body = bands[z, inner][0]
                if (z, inner) not in deepest:
                    d = body.depth(*p, m)
                    deepest[z, inner] = d + DEPTH_TOLERANCE
                    if d >= m:
                        add(f'{where}: starts {m} m or more inside no-fly box '
                            f'{name}: no way out of it can be checked')
                if _segment_deeper(p, q, body, deepest[z, inner], m, limits.sample_step):
                    add(f'{path} goes deeper into no-fly box {name} than the plan starts')
            if not found:
                continue
            if getattr(limits.no_fly[z], 'prior', False):
                known = True
            else:
                # Seen since: the zone itself holds against a leg flown, its margin not.
                band(z, p, inner)                       # makes the zone's bands
                known = (not margins_on_flown and start > 0 and not _segment_hits(
                    p, q, bands[z, inner][0], limits.sample_step))
            if not (known and again()):
                result.errors.extend(found)

    pos = (home[0], home[1], 0.0) if initial is None else tuple(map(float, initial))
    # Started off the lot (drifted past its edge): no further off, and once back over it,
    # not off again (Codex, PR 19). 从地块外开始（漂移越过了边界）时，不能更远；回到地块
    # 上方以后不能再出去。
    off_allowed = (off_lot(limits.lot, pos[0], pos[1]) + DEPTH_TOLERANCE
                   if limits.lot and initial is not None else 0.0)
    for i, skill in enumerate(plan, 1):
        where = f'skill {i} ({type(skill).__name__})'
        if isinstance(skill, Takeoff) and (i > 1 or initial is not None):
            err(f'{where}: takeoff is only allowed as the first skill')
        if isinstance(skill, TERMINAL) and i < len(plan):
            err(f'{where}: nothing may follow land or return_home')

        if isinstance(skill, Takeoff):
            nxt = (home[0], home[1], skill.altitude)
        elif isinstance(skill, GoTo):
            nxt = (skill.north, skill.east, skill.altitude)
            if skill.look_at is not None and len(skill.look_at) != 2:
                err(f'{where}: look_at must be (north, east)')
        elif isinstance(skill, ReturnHome):
            nxt = (home[0], home[1], pos[2])
        else:
            nxt = pos
            if isinstance(skill, Hover) and not 0 <= skill.seconds <= limits.max_hover:
                err(f'{where}: hover {skill.seconds} s is outside 0..{limits.max_hover} s')
            if isinstance(skill, (TakePhoto, Scan, Decide)) and not skill.label.strip():
                err(f'{where}: label is empty')
            if isinstance(skill, (Hover, TakePhoto, Scan, Decide)):
                for box, m in zip(boxes[inside(pos)], margins):
                    if box is not None and box.contains(*pos):
                        err(f'{where}: within {m} m of no-fly box '
                            f'{box.name or "?"}: move out of it first')

        if isinstance(skill, Takeoff) and skill.altitude > limits.max_takeoff:
            err(f'{where}: takeoff to {skill.altitude:.1f} m, the limit is '
                f'{limits.max_takeoff} m; climb on from there')
        if nxt != pos:
            if not limits.min_altitude <= nxt[2] <= limits.max_altitude:
                err(f'{where}: altitude {nxt[2]:.1f} m is outside '
                    f'{limits.min_altitude}..{limits.max_altitude} m')
            away = math.hypot(nxt[0] - home[0], nxt[1] - home[1])
            if away > limits.max_distance:
                err(f'{where}: {away:.1f} m from home, the limit is {limits.max_distance} m')
            off = leaves_lot(pos, nxt, limits.lot, limits.sample_step, off_allowed)
            if off is not None:
                err(f'{where}: path from {_fmt(pos)} to {_fmt(nxt)} leaves the lot at '
                    f'(N {off[0]:.1f}, E {off[1]:.1f})')
            if off_allowed > 0.0:
                # Only as far off as the plan still is. 只放宽到计划此刻仍在地块外的距离。
                still = off_lot(limits.lot, nxt[0], nxt[1])
                off_allowed = 0.0 if still == 0.0 else min(off_allowed, still + DEPTH_TOLERANCE)
            # The column is upright and round: a leg between two points of it is in it. A
            # leg across its edge is checked in two parts, as the planner checks each point
            # (Codex, PR 27): in the column, by what stands in it; out of it, from the
            # edge, where a plan may start, within a margin, and no nearer than there; into
            # it, no nearer than the nearer of its ends, one of them the edge.
            # 通道是竖直的圆柱：两端都在里面的一段整段都在里面。跨过边界的一段分两部分检查，
            # 与路径规划逐点检查一致（Codex，PR 27）：通道内只算通道内的东西；出通道从边界
            # 算起，可以从余量以内开始，不能比边界处更近；进通道不能比两端中较近的一端更近。
            path = f'{where}: path from {_fmt(pos)} to {_fmt(nxt)}'
            again = _Once(lambda a=pos, b=nxt: bool(flown) and along_flown(
                flown, a, b, limits.sample_step))
            if inside(pos) == inside(nxt):
                check_leg(where, path, pos, nxt, inside(pos), False, again)
            else:
                edge = column_crossing(limits, home, pos, nxt)
                into = inside(nxt)
                check_leg(where, path, pos, edge, not into, into, again)
                check_leg(where, path, edge, nxt, into, into, again)
        pos = nxt
    # The final descent (land or return_home) goes straight down.
    for box in boxes[inside(pos)]:
        if box is not None and _segment_hits(pos, (pos[0], pos[1], 0.0), box,
                                             limits.sample_step):
            err(f'landing at {_fmt(pos)} descends into no-fly box {box.name or "?"}')
    return result


class _Once:
    """A question asked at most once: its answer kept."""

    def __init__(self, ask: Callable[[], bool]) -> None:
        self._ask: Optional[Callable[[], bool]] = ask
        self._answer = False

    def __call__(self) -> bool:
        if self._ask is not None:
            self._answer, self._ask = self._ask(), None
        return self._answer


def _fmt(p) -> str:
    return f'(N {p[0]:.1f}, E {p[1]:.1f}, alt {p[2]:.1f})'


def describe(skill: Skill) -> str:
    """One line, for logs and for showing a plan to a person."""
    if isinstance(skill, Takeoff):
        return f'takeoff to {skill.altitude:.1f} m'
    if isinstance(skill, GoTo):
        s = f'go to N {skill.north:.1f} E {skill.east:.1f} alt {skill.altitude:.1f}'
        if skill.look_at is not None:
            s += f', facing N {skill.look_at[0]:.1f} E {skill.look_at[1]:.1f}'
        return s
    if isinstance(skill, Hover):
        return f'hover {skill.seconds:.0f} s'
    if isinstance(skill, TakePhoto):
        if skill.gimbal_pitch is not None:
            return f'take photo "{skill.label}" with the gimbal at {skill.gimbal_pitch:.0f} deg'
        return f'take photo "{skill.label}"'
    if isinstance(skill, Scan):
        return f'depth scan "{skill.label}"'
    if isinstance(skill, Decide):
        return f'decide next steps ({skill.label})'
    if isinstance(skill, ReturnHome):
        return 'return home and land'
    return 'land'
