# Copyright 2026 Yue Zhang
# SPDX-License-Identifier: Apache-2.0
"""
Judging gutter photos: crop each to its segment, judge it, keep to the home inspected.

GutterTask answers MissionNode's photo callback; the flight itself (finding
and surveying the house, choosing what to photograph) is HouseTask's
(house_task.py). Callbacks from MissionNode:
  Scan     -> DepthCamera.capture           (depth frame -> points)
  Decide   -> on_decide (HouseTask)         (worker thread)
  photo    -> on_photo: crop to the segment, judge in the background
水槽照片的判断：每张裁剪到对应的段再判断，只判断目标户的部分。飞行本身由 HouseTask 负责。
"""

from concurrent.futures import Future, ThreadPoolExecutor
from dataclasses import dataclass, field
import math
import threading
from typing import Callable, Dict, List, Optional, Sequence, Tuple, TYPE_CHECKING

import numpy as np
from wukong_flight.skills import Limits
from wukong_perception.geometry import channel_bottom_share, photo_lens, photo_project

from .inspection import InspectionConfig, PhotoTarget
from .judge import Judge, Verdict
from .world import WorldMap

if TYPE_CHECKING:
    from wukong_flight.mission_node import MissionNode

COMPASS_BEARING = {'north': 0, 'northeast': 45, 'east': 90, 'southeast': 135, 'south': 180,
                   'southwest': 225, 'west': 270, 'northwest': 315}
# Added to a scan's label for the down camera's half of it. 下视相机那一半扫描的标签后缀。
DOWN_LABEL = ' (down)'

SEGMENT_QUESTION = (
    'This picture is cropped to ONE segment of a roof gutter: the white channel running '
    'across the picture along the bottom edge of the roof right in front of the camera, '
    'seen from the side and slightly above. Judge only that gutter, the one closest to the '
    'camera. Ignore any other gutter further away, for example one going away from the '
    'camera around a corner of the roof: it is inspected separately. The darkened strips at '
    'the left and right edges belong to the neighbouring segments: ignore anything that is '
    'only in those strips. Is there anything in this gutter segment (leaves, debris, a pile '
    'of material) that means it needs cleaning? Seen from this angle, debris in a gutter '
    'usually sticks up above its outer lip and shows against the roof behind it: anything '
    "sitting along the gutter's edge counts, even if most of it is seen against the roof. "
    'If debris reaches into the bright part even a little, the answer is yes. Answer unclear '
    'only when the gutter itself cannot be seen well enough. Ignore the roof surface and the '
    'wall themselves.')
# The question for a photo from above (the gimbal camera, OBSTACLE_AVOIDANCE.md L1,
# level 0): the channel's inside shows, and what lies flat on its bottom counts.
# 从上方拍的照片（云台相机，视点阶梯第 0 级）的提问：能看到槽内，平躺在槽底的东西也算。
ABOVE_QUESTION = (
    'This picture is cropped to ONE segment of a roof gutter, seen from above and from outside '
    'the house: the open channel running across the picture along the bottom edge of the roof, '
    'with the roof above it in the picture and the ground or the wall below it. Judge only '
    'the inside of that channel. The darkened strips at the left and right edges belong to the '
    'neighbouring segments: ignore anything that is only in those strips. Is there anything '
    'in the channel (leaves, silt, a pile of material, standing water) that means it needs '
    'cleaning? Debris often lies flat on the bottom of the channel, well below its outer '
    'edge: anything lying inside the bright part of the channel, even a little, means yes. '
    "A shadow is not debris (the drone's own shadow may fall on the roof or the gutter). "
    'Answer unclear only when the inside of the channel cannot be seen well enough. Ignore '
    'the roof surface, the wall and the ground themselves.')
# A photo that shows less than this share of the gutter's bottom, by geometry
# (knowledge/skills/channel-bottom-in-view), and finds nothing, reports the section as
# partly inspected, never as clean (OBSTACLE_AVOIDANCE.md L1). A level photo shows
# none of it; from above, 60 deg or more down, about half or more.
# 按几何算，照片能看到的槽底少于这个比例且没发现问题时，报“部分检查”，不报“干净”。
SHOWN_ENOUGH = 1 / 3
LEVEL_NOTE = ('Seen from the side only: debris lying on the bottom of the gutter, below its '
              'outer edge, does not show from here, so this section was only partly inspected.')


@dataclass
class GutterRequest:
    """What the user asked for, as the planner understood it."""

    understood: str
    house: str
    sides: List[str] = field(default_factory=list)   # compass words; empty = all gutters


def matching_gutters(eaves: Sequence, sides: Sequence[str]) -> Optional[List[str]]:
    """Names of the eaves facing the requested directions; None means all."""
    if not sides:
        return None
    out = []
    for e in eaves:
        for side in sides:
            b = COMPASS_BEARING.get(side.lower().strip())
            if b is None:
                continue
            d = abs((e.side_bearing_deg - b + 180) % 360 - 180)
            if d <= 67.5:
                out.append(e.name)
                break
    return out


Box = Tuple[int, int, int, int]


# Context either side of what is judged, as a share of the segment's width: the
# neighbouring stretches, darkened. 判断范围两侧保留的参照宽度（占段宽的比例），调暗显示。
CONTEXT = 0.08


def crop_box(target: PhotoTarget, pose: Sequence[float], size: Tuple[int, int] = (1920, 1080),
             margin: float = CONTEXT) -> Optional[Tuple[Box, Tuple[int, int]]]:
    """
    Pixel box (left, top, right, bottom) around the segment in a photo.

    From the vehicle pose when the photo was taken, both segment ends at gutter
    height (left/right), and points 0.6 m above and 0.9 m below its middle
    (top/bottom). Also returns the segment's own columns (u0, u1) inside the
    box; the margin outside them shows the neighbours. None if the segment is
    not in front of the camera.
    用拍照时的位姿把水槽段的两端投影到图像上，求出裁剪框。
    """
    mid = ((target.start[0] + target.end[0]) / 2, (target.start[1] + target.end[1]) / 2)
    # Top 0.6 m above the gutter. Not much more: a gutter further away (round
    # a corner) appears higher in the picture and should be cut off (at 0.7 m,
    # in M2, one was judged). Not less: the altitude estimate is up to ~0.45 m
    # off the truth in Gazebo, and a vehicle lower than it believes sees the
    # gutter higher; at 0.4 m a gutter was once 1 px above the crop.
    # 上边缘在水槽上方 0.6 米。不能再大：远处的水槽（转角后面的）在画面中更靠上，应当
    # 裁掉（M2 时取 0.7 米，曾判断了这样的水槽）。不能再小：Gazebo 中高度估计与真值
    # 相差可达约 0.45 米，飞机实际比估计低时水槽在画面中更靠上；取 0.4 米时水槽曾高出
    # 裁剪框 1 个像素。
    # Bottom 0.9 m below: a gutter measured a little too far away (a skewed
    # eave line) appears lower in the picture than predicted. 下边缘放宽到 0.9 米：
    # 位置估计偏远的水槽在画面中比预测的更低。
    pts = np.array([[*target.start, target.height], [*target.end, target.height],
                    [*mid, target.height + 0.6], [*mid, target.height - 0.9]])
    if len(pose) >= 8:
        # From above, rows run across the gutter: 0.8 m in towards the roof (top
        # of the picture) to 0.8 m out (bottom), for the same errors of position
        # and altitude, at both ends: a gutter seen a little askew runs across the
        # picture at a slant. 从上方拍时，行沿水槽横向分布：两端各取向内（画面上方）
        # 0.8 米和向外 0.8 米；稍有斜视时水槽在画面中是斜的。
        out = _outward(target)
        ends = [target.start, target.end]
        pts = np.array([[*target.start, target.height], [*target.end, target.height]]
                       + [[p[0] - 0.8 * out[0], p[1] - 0.8 * out[1], target.height + 0.2]
                          for p in ends]
                       + [[p[0] + 0.8 * out[0], p[1] + 0.8 * out[1], target.height]
                          for p in ends])
        uvd = photo_project(pts, pose)
        if np.any(uvd[:, 2] <= 0.5) or not np.all(np.isfinite(uvd)):
            return None
        uvd = np.vstack([uvd[:2], uvd[2:4][np.argmin(uvd[2:4, 1])],
                         uvd[4:6][np.argmax(uvd[4:6, 1])]])
    else:
        uvd = photo_project(pts, pose)
    if np.any(uvd[:, 2] <= 0.5) or not np.all(np.isfinite(uvd)):
        return None
    u0, u1 = sorted(uvd[:2, 0])
    pad = (u1 - u0) * margin
    left, right = max(0, int(u0 - pad)), min(size[0], int(math.ceil(u1 + pad)))
    top, bottom = max(0, int(uvd[2, 1])), min(size[1], int(math.ceil(uvd[3, 1])))
    if right - left < 64 or bottom - top < 32:
        return None
    return (left, top, right, bottom), (int(round(u0)) - left, int(round(u1)) - left)


def _outward(target: PhotoTarget) -> Tuple[float, float]:
    """Return the unit vector across the segment, towards its viewpoint (out from the house)."""
    dn, de = target.end[0] - target.start[0], target.end[1] - target.start[1]
    n = math.hypot(dn, de) or 1.0
    out = (de / n, -dn / n)
    vn = target.viewpoint[0] - target.start[0]
    ve = target.viewpoint[1] - target.start[1]
    return out if out[0] * vn + out[1] * ve >= 0 else (-out[0], -out[1])


def _samples(target: PhotoTarget, pose, step: float = 0.05):
    """(s, u): points every step along the segment (metres from its start) and their columns."""
    a, b = np.array(target.start, float), np.array(target.end, float)
    length = float(np.linalg.norm(b - a))
    s = np.linspace(0.0, length, max(2, int(length / step) + 1))
    xy = a + np.outer(s / max(length, 1e-9), b - a)
    uvd = photo_project(np.column_stack([xy, np.full(len(s), target.height)]), pose)
    ok = (uvd[:, 2] > 0.5) & np.isfinite(uvd[:, 0])
    return s[ok], uvd[ok, 0]


def stretch_in_columns(target: PhotoTarget, pose: Sequence[float], c0: float,
                       c1: float) -> Optional[Tuple[float, float]]:
    """Part of the segment that appears between columns c0 and c1: (from, to) in metres."""
    s, u = _samples(target, pose)
    inside = (u >= c0 - 0.5) & (u <= c1 + 0.5)
    if not inside.any():
        return None
    return float(s[inside].min()), float(s[inside].max())


def along_at_column(target: PhotoTarget, pose: Sequence[float], c: float) -> Optional[float]:
    """Where along the segment (metres from its start) column c falls; None if off it."""
    s, u = _samples(target, pose)
    if len(s) < 2 or not (min(u) <= c <= max(u)):
        return None
    order = np.argsort(u)          # a straight line projects to a monotonic run of columns
    return float(np.interp(c, u[order], s[order]))


HOME_CLEARANCE = 0.75   # m: a boundary this close to the home's own point is in doubt


def _along_line(target: PhotoTarget, p) -> float:
    """Where p lies along the segment's line, in metres from its start (may be outside it)."""
    a, b = np.array(target.start, float), np.array(target.end, float)
    length = float(np.linalg.norm(b - a))
    return float((np.array(p, float) - a) @ (b - a) / length) if length > 1e-9 else 0.0


def point_along(target: PhotoTarget, s: float) -> Tuple[float, float]:
    a, b = np.array(target.start, float), np.array(target.end, float)
    length = float(np.linalg.norm(b - a))
    p = a + (b - a) * (s / length if length > 1e-9 else 0.0)
    return (round(float(p[0]), 3), round(float(p[1]), 3))


def column_of(p: Sequence[float], height: float, pose: Sequence[float]) -> Optional[float]:
    """Image column of a point at the given height, None if behind the camera."""
    u, _, d = photo_project(np.array([[p[0], p[1], height]]), pose)[0]
    return float(u) if d > 0.5 and np.isfinite(u) else None


def _wall_rows(target: PhotoTarget, pose, size) -> Tuple[int, int]:
    """Rows from just above the gutter to 2.5 m below it: the wall shows where homes meet."""
    mid = ((target.start[0] + target.end[0]) / 2, (target.start[1] + target.end[1]) / 2)
    uvd = photo_project(np.array([[*mid, target.height + 0.4], [*mid, target.height - 2.5]]),
                        pose)
    top = int(max(0, min(size[1] - 1, uvd[0, 1])))
    bottom = int(max(top + 1, min(size[1], math.ceil(uvd[1, 1]))))
    return top, bottom


def _save_crop(path: str, box, judged, suffix: str = '_segment.jpg') -> Optional[str]:
    """
    Save the box of the photo, darkening outside the judged columns (full-image columns).

    The darkened strips show the neighbouring stretches for context; the judge
    is told to ignore them. 调暗判断范围以外的部分：保留上下文，但不参与判断。
    """
    from PIL import Image, ImageDraw
    try:
        with Image.open(path) as img:
            crop = img.convert('RGB').crop(tuple(int(v) for v in box))
    except OSError:
        return None
    if judged is not None:
        w, h = crop.size
        u0, u1 = judged[0] - box[0], judged[1] - box[0]
        mask = Image.new('L', crop.size, 0)
        d = ImageDraw.Draw(mask)
        if u0 > 1:
            d.rectangle([0, 0, int(u0) - 1, h], fill=150)
        if u1 < w - 1:
            d.rectangle([int(math.ceil(u1)) + 1, 0, w, h], fill=150)
        crop = Image.composite(Image.new('RGB', crop.size, (0, 0, 0)), crop, mask)
    out = path[:-4] + suffix
    crop.save(out, quality=92)
    return out


def apply_boundaries(verdicts: List[Verdict]) -> List[Verdict]:
    """
    Let a boundary between homes seen in one photo bound the others on that gutter.

    A stretch lying wholly past a boundary (seen from the home being inspected)
    is the neighbour's and is set aside; one partly past it may have been judged
    on the neighbour's gutter, so it becomes unclear and keeps only its own part.
    一张照片里看到的户界同样约束同一条水槽的其他照片：完全在分界之外的段属于邻居，
    剔除；部分越过分界的段可能判断的是邻居家的水槽，改为“看不清”，只保留自家部分。
    """
    seen: Dict[str, List[Tuple[Tuple[float, float], str]]] = {}
    for v in verdicts:
        if v.extra.get('boundary'):
            seen.setdefault(v.extra['gutter'], []).append((v.extra['boundary'], v.label))
    for v in verdicts:
        x = v.extra
        if not x.get('home') or v.needs_attention in ('skipped', 'neighbour'):
            continue
        a, b = np.array(x['from'], float), np.array(x['to'], float)
        length = float(np.linalg.norm(b - a))
        if length < 1e-6:
            continue
        d = (b - a) / length
        t_home = float((np.array(x['home'], float) - a) @ d)
        lo, hi, why = 0.0, length, ''
        for p, other in seen.get(x['gutter'], []):
            if other == v.label:
                continue                      # its own boundary is already applied
            tb = float((np.array(p, float) - a) @ d)
            if tb >= t_home and tb < hi:
                hi, why = tb, other
            elif tb < t_home and tb > lo:
                lo, why = tb, other
        if hi - lo < 0.3:
            v.needs_attention, v.confidence = 'neighbour', 'medium'
            v.findings = f'Past the boundary between homes seen in "{why}": the neighbour\'s.'
        elif lo > 0.05 or hi < length - 0.05:
            v.needs_attention, v.confidence = 'unclear', 'low'
            v.findings += (f' Part of this stretch lies past the boundary between homes seen in '
                           f'"{why}", so the judgement may be about the neighbour\'s gutter.')
            p0, p1 = a + d * lo, a + d * hi
            x['from'] = [round(float(p0[0]), 3), round(float(p0[1]), 3)]
            x['to'] = [round(float(p1[0]), 3), round(float(p1[1]), 3)]
    return verdicts


class GutterTask:
    """
    Judges the photos of one gutter inspection; subclasses fly it (HouseTask).

    Photos are judged in worker threads while the drone flies on; collect()
    gathers the verdicts after landing. 照片在后台线程中判断，飞机继续飞；落地后收集结果。
    """

    def __init__(self, world: WorldMap, request: GutterRequest, start: Tuple[float, float],
                 out_dir: str, judge: Judge, instruction: str,
                 cfg: InspectionConfig = InspectionConfig(),
                 log: Callable[[str], None] = print) -> None:
        self.world, self.request, self.start = world, request, start
        self.out_dir, self.judge, self.instruction = out_dir, judge, instruction
        self.cfg, self.log = cfg, log
        self.depth = None                       # DepthCamera, set by attach()
        # The clock the depth images are stamped with (pose_history.PX4_CLOCK
        # in Gazebo, COMPANION_CLOCK with a real camera): set before attach().
        # 深度图像打时间戳用的时钟（Gazebo 为 PX4_CLOCK，真实相机为 COMPANION_CLOCK），
        # 在 attach() 之前设置。
        self.depth_clock: Optional[str] = None
        self.targets: Dict[str, PhotoTarget] = {}
        self.skipped: list = []
        self.decide_note = ''
        self._pool = ThreadPoolExecutor(max_workers=2, thread_name_prefix='judge')
        self._lock = threading.Lock()
        self._futures: List[Tuple[str, str, Future]] = []
        # Whether the vehicle has the gimbal camera (sensor class A+D): None asks
        # the vehicle, which has one if PX4 reports a gimbal's attitude; True or
        # False says so (the offline check). 车上是否有云台相机：None 时看 PX4 是否
        # 报告云台姿态；True/False 直接指定（离线检查）。
        self.gimbal: Optional[bool] = None
        self.gimbal_used: Optional[bool] = None     # what has_gimbal() said for the photos
        # Whether the vehicle has class A+D's down-looking depth camera: None asks the
        # camera (it has one if its camera info has come); True or False says so (the
        # offline check, a replay). 车上是否有 A+D 的下视深度相机：None 时看是否收到了它的
        # 相机参数；True/False 直接指定（离线检查、重放）。
        self.down_camera: Optional[bool] = None
        self.down = None                        # the down camera's DepthCamera, by attach()
        self._node = None

    def attach(self, node: 'MissionNode', record_depth: bool = False) -> None:
        """
        Wire the callbacks into a MissionNode (needs a ROS node for the depth topics).

        record_depth: keep the depth behind every frame, to replay the decisions
        (replay.Recorder). 保留每一帧的深度，用于重放决策。
        """
        from wukong_perception.depth_camera import DepthCamera
        if self.depth_clock is None:
            raise ValueError('say which clock the depth images are stamped with (depth_clock)')
        # Frames in flight too, with the pose at the moment each was imaged.
        # 也取飞行中的帧，用成像时刻的位姿转换。
        self.depth = DepthCamera(node, node.pose_at, self.depth_clock, record=record_depth)
        # Class A+D's down-looking camera, if the vehicle has one: its scans and its
        # frames in flight join the forward camera's, one source of depth.
        # A+D 的下视相机（如果有）：它的扫描和飞行中的帧并入前视相机的，作为同一个深度来源。
        self.down = DepthCamera(node, node.pose_at, self.depth_clock,
                                image_topic='/depth_down/image',
                                info_topic='/depth_down/camera_info', camera='down',
                                share=self.depth)
        self._node = node
        node.on_scan = self._scan
        node.on_decide = self.on_decide
        node.on_land_spots = getattr(self, 'land_spots', None)
        node.on_photo = self.on_photo

    def _scan(self, label: str, pose: Sequence[float], done: Callable[[bool], None]) -> None:
        """
        Take a scan with every depth camera the vehicle has; then done(any of them saw).

        The down camera's is labelled DOWN_LABEL more, after the forward camera's.
        下视相机的扫描标签后加 DOWN_LABEL，排在前视相机的之后。
        """
        cameras = [self.depth] + ([self.down] if self.has_down_camera() else [])
        results: List[bool] = []

        def one(ok: bool) -> None:
            results.append(ok)
            if len(results) == len(cameras):
                done(any(results))
        for c in cameras:
            c.capture(label if c is self.depth else label + DOWN_LABEL, pose, one)

    def has_down_camera(self) -> bool:
        """Return whether the vehicle has class A+D's down-looking depth camera."""
        if self.down_camera is not None:
            return self.down_camera
        return self.down is not None and self.down.ready

    def on_decide(self, label: str, pose: Sequence[float]
                  ) -> Tuple[Optional[list], Optional[Limits], str]:
        """Answer a Decide skill: what to fly next (the subclass decides)."""
        raise NotImplementedError

    def has_gimbal(self) -> bool:
        """Return whether the gutters can be photographed from above with the gimbal camera."""
        if self.gimbal is not None:
            return self.gimbal
        if self._node is None:
            return False
        return bool(self._node.link.gimbal_seen)

    def on_photo(self, label: str, path: str, pose: Sequence[float]) -> None:
        import time
        target = self.targets.get(label)
        fut = self._pool.submit(self._inspect_one, label, path, target, tuple(pose), time.time())
        with self._lock:
            self._futures.append((label, path, fut))

    def _inspect_one(self, label: str, path: str, target: Optional[PhotoTarget], pose,
                     t: float) -> Verdict:
        """
        Crop the photo to its segment and judge it; the report says what was judged.

        The stretch reported ('from'/'to') is the part of the segment inside the
        judged columns, by the recorded pose: not the plan, which may run off the
        picture or past a party wall. A segment not in the picture at all is
        reported as not inspected rather than judged from the whole photo.
        报告的范围是按记录的位姿、实际落在判断区域内的那一段，不是计划的范围。
        段完全不在画面里时报“未检查”，不再用整张照片代替。
        """
        if target is None:
            v = self.judge.judge(self.instruction, label, 'Does this need attention?', path)
            v.path = path
            return v
        extra = {'gutter': target.gutter, 'segment': target.segment,
                 'segments': target.segments, 'from': list(target.start),
                 'to': list(target.end), 'planned_from': list(target.start),
                 'planned_to': list(target.end), 'height': target.height,
                 'full_photo': path, 't': t, 'pose': list(pose)}
        if target.home is not None:
            extra['home'] = list(target.home)
        try:
            from PIL import Image
            with Image.open(path) as img:
                size = img.size
        except OSError as e:
            return Verdict(label, path, 'skipped', 'low', f'not inspected: no photo ({e})',
                           extra=extra)
        found = crop_box(target, pose, size)
        if found is None:
            return Verdict(label, path, 'skipped', 'low', 'not inspected: the segment is not '
                           'in the picture (by the recorded pose)', extra=extra)
        box, (u0, u1) = found
        bright = (max(0.0, box[0] + u0), min(float(size[0]), box[0] + u1))
        judged, note = bright, ''
        if target.home is not None:
            judged, note, boundary, status = self._home_side(path, target, pose, bright, size)
            if boundary is not None:
                extra['boundary'] = list(boundary)
            if status == 'neighbour':
                return Verdict(label, path, 'neighbour', 'medium', note, extra=extra)
            if status == 'doubt':
                return Verdict(label, path, 'unclear', 'low', note, extra=extra)
        stretch = stretch_in_columns(target, pose, *judged)
        if stretch is None:
            return Verdict(label, path, 'skipped', 'low', 'not inspected: the segment is not '
                           'in the judged part of the picture', extra=extra)
        extra['from'], extra['to'] = (list(point_along(target, s)) for s in stretch)
        extra['columns'] = [round(judged[0], 1), round(judged[1], 1)]
        extra['rows'] = [box[1], box[3]]
        # Only the usual context either side of what is judged. Past a boundary
        # seen, the rest of the segment is the neighbour's, and a wide darkened
        # stretch of it was judged once (Gazebo, a shaded north gutter: their
        # debris 1.2 m past the boundary, with 0.35 m to judge). 判断范围两侧只留
        # 通常宽度的参照。分界以外是邻居家的；曾有一大片调暗的邻居部分被拿来判断（Gazebo，
        # 背光的北檐：分界外 1.2 米处是邻居家的杂物，而要判断的只有 0.35 米）。
        pad = CONTEXT * (u1 - u0)
        box = (max(box[0], int(judged[0] - pad)), box[1],
               min(box[2], int(math.ceil(judged[1] + pad))), box[3])
        to_judge = _save_crop(path, box, judged)
        if to_judge is None:
            return Verdict(label, path, 'skipped', 'low', 'not inspected: could not crop the '
                           'photo', extra=extra)
        above = len(pose) >= 8
        extra['view'] = 'above' if above else 'level'
        a, b = (point_along(target, s) for s in stretch)
        extra['bottom_shown'] = round(channel_bottom_share(
            photo_lens(pose), a, b, _outward(target), target.height), 2)
        question = ABOVE_QUESTION if above else SEGMENT_QUESTION
        v = self.judge.judge(self.instruction, label, question, to_judge)
        v.path = to_judge
        if extra['bottom_shown'] < SHOWN_ENOUGH and v.needs_attention == 'no':
            v.needs_attention = 'partly'
            note = (LEVEL_NOTE if not above else
                    f'Only {extra["bottom_shown"]:.0%} of the bottom of the gutter shows from '
                    'here, so this section was only partly inspected.') + ' ' + note
            note = note.strip()
        v.findings = (v.findings + ' ' + note).strip()
        v.extra = extra
        return v

    def _home_side(self, path: str, target: PhotoTarget, pose, bright, size):
        """
        Return (columns, note, boundary, status): the inspected home's part of the strip.

        Asks where one home ends in a crop showing the wall below the gutter.
        A boundary seen: keep the home's side of it, wherever the plan put the
        party wall. None seen: keep only the claimed part (the plan's reading of
        the boundary). status: 'ok'; 'neighbour' (the whole strip is past the
        boundary); 'doubt' (a boundary right at the point known to be the home's).
        找出照片里两户的分界：看到分界就只保留目标户一侧（不论计划把共用墙放在哪里）；
        没看到就只保留计划认定属于目标户的部分。
        """
        c0, c1 = bright
        width = max(c1 - c0, 1.0)
        u_home = column_of(target.home, target.height, pose)
        wall = _wall_rows(target, pose, size)
        bpath = _save_crop(path, (int(c0), wall[0], int(math.ceil(c1)), wall[1]), None,
                           '_boundary.jpg')
        at, why = (None, '') if bpath is None or u_home is None else \
            self.judge.find_boundary(bpath, (u_home - c0) / width)
        if at is not None:
            # Toward the row's end there is no neighbour: whatever was seen there
            # (in Gazebo, the end corner) is not a party wall. 朝整排尽头没有邻居：
            # 在那边看到的（Gazebo 中是尽头的转角）不是共用墙。
            s_b = along_at_column(target, pose, c0 + at * width)
            s_home = _along_line(target, target.home)
            if s_b is not None and not target.walls[0 if s_b < s_home else 1]:
                at = None
        if at is None:
            if target.claim is None:
                return bright, '', None, 'ok'
            cols = [column_of(p, target.height, pose) for p in target.claim]
            if any(c is None for c in cols):
                return bright, '', None, 'ok'
            lo, hi = max(c0, min(cols)), min(c1, max(cols))
            if hi - lo < 1.0:
                return None, ('Past the boundary between homes read from the overview photo: '
                              "the neighbour's, not inspected."), None, 'neighbour'
            return (lo, hi), '', None, 'ok'
        bc = c0 + at * width
        s_b = along_at_column(target, pose, bc)
        boundary = point_along(target, s_b) if s_b is not None else None
        where = f'A boundary between homes shows {at:.0%} across this stretch ({why})'
        s_home = _along_line(target, target.home)
        if s_b is None or abs(s_b - s_home) < HOME_CLEARANCE:
            # At the point known to be inside the home: the reading is wrong, or
            # the answer is. (A boundary just anywhere in a picture that also shows
            # that point is fine: in Gazebo one was 1.1 m from it, correctly.)
            # 分界就在已知属于目标户的那一点上：要么户界读错了，要么回答错了。
            return None, (where + ', where the home being inspected should be: where this '
                          'home ends is in doubt, so this stretch was not judged.'), boundary, \
                'doubt'
        side = (c0, bc) if u_home < bc else (bc, c1)
        if side[1] - side[0] < 0.05 * width:
            return None, where + ": the rest is the neighbour's, not inspected.", boundary, \
                'neighbour'
        return side, where + "; only this home's side of it was judged.", boundary, 'ok'

    # -- after landing --------------------------------------------------------------

    def pending(self) -> int:
        with self._lock:
            return sum(not f.done() for _, _, f in self._futures)

    def collect(self, timeout: float) -> List[Verdict]:
        import time
        end = time.monotonic() + timeout
        out = []
        with self._lock:
            futures = list(self._futures)
        for label, path, fut in futures:
            try:
                out.append(fut.result(timeout=max(0.0, end - time.monotonic())))
            except Exception as e:   # noqa: B902 - report, go on
                note = 'timed out' if not fut.done() else f'failed: {e}'
                out.append(Verdict(label, path, 'pending', 'low', f'judgement {note}'))
        self._pool.shutdown(wait=False, cancel_futures=True)
        return apply_boundaries(out)
