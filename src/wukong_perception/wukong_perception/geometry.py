# Copyright 2026 Yue Zhang
# SPDX-License-Identifier: Apache-2.0
"""
Depth images to points, eave lines and their segments.

Pure numpy, no ROS: tested with synthetic point clouds (test/test_geometry.py).
纯 numpy、不依赖 ROS，用合成点云测试。

Frames: points are (north, east, height) in metres, in the same frame as the
vehicle pose (the plan frame); height is above the takeoff point.
点的坐标是（北, 东, 高度），与飞机位姿同一坐标系，高度相对起飞点。
"""

from dataclasses import dataclass
import math
import os
from typing import List, Optional, Sequence, Tuple

import numpy as np

# PX4 x500_depth: OAK-D Lite 0.132 m ahead, 0.26 m above the body origin,
# level and facing forward. (forward, right, down) in metres.
# 相机安装位置：机体前方 0.132 米、上方 0.26 米，水平朝前。
CAMERA_OFFSET_FRD = (0.132, 0.0, -0.26)

# A camera's mount: the rotation taking the camera's own frame (x along the optical
# axis, y to the image's right, z to its bottom) to the body's FRD frame. None is
# the forward camera's: level, facing forward. 相机安装旋转：把相机自身坐标系（x 沿光轴，
# y 指向图像右侧，z 指向图像下方）转到机体 FRD 坐标系。None 表示前视相机：水平朝前。
Mount = Optional[np.ndarray]

# Class A+D (sim/vehicle.py, x500_wukong): the down-looking depth camera, behind
# the body and below its plate, pointing straight down with the image's right
# towards the nose. Its optical axis is the body's down, the image's right the
# body's forward, the image's bottom the body's right. 下视深度相机：机体后部、机身板
# 下方，竖直朝下，图像右侧朝机头。
DOWN_OFFSET_FRD = (-0.130, -0.019, -0.188)
DOWN_MOUNT = np.array([[0.0, 1.0, 0.0],
                       [0.0, 0.0, 1.0],
                       [1.0, 0.0, 0.0]])
# The depth cameras a vehicle may carry, by name: (offset_frd, mount). Every frame
# recorded for replay names its camera. 飞机可能装的深度相机，按名称：（安装位置，安装
# 旋转）。为重放记录的每一帧都写明来自哪台相机。
DEPTH_CAMERAS = {'forward': (CAMERA_OFFSET_FRD, None), 'down': (DOWN_OFFSET_FRD, DOWN_MOUNT)}

# The gimbal's photo camera (PX4's gimbal in x500_wukong): it pitches about an
# axis 0.041 m ahead of the body origin and 0.098 m above it, the lens 0.033 m
# further along the optical axis. 云台照相机：俯仰轴在机体原点前方 0.041 米、上方
# 0.098 米，镜头再沿光轴向前 0.033 米。
GIMBAL_PIVOT_FRD = (0.041, 0.0, -0.098)
GIMBAL_LENS = 0.033

# Effective depth range R (docs/OBSTACLE_AVOIDANCE.md section 3): readings
# beyond it are dropped, as if nothing had returned. A real OAK-D Lite is not
# reliable on leaves much beyond 10 m, so M4 works with 10 m: the default since
# 2026-11-30, when every scenario had passed with it, offline and in Gazebo
# (townhouse rows not yet every time; OBSTACLE_AVOIDANCE.md section 8, item 1). Before,
# 18.5 m (just inside Gazebo's 19.1 m clip). WUKONG_DEPTH_RANGE sets another,
# e.g. 18.5 (sim/mission_check.py --depth-range, eval_m2.sh with DEPTH_RANGE=18.5).


def depth_range_from(text: str) -> float:
    """Return the depth range given as text (WUKONG_DEPTH_RANGE): a positive number of metres."""
    try:
        r = float(text)
    except ValueError:
        r = math.nan
    if not (math.isfinite(r) and r > 0.0):
        raise ValueError(f'WUKONG_DEPTH_RANGE must be a positive number of metres, not {text!r}')
    return r


DEPTH_RANGE = depth_range_from(os.environ.get('WUKONG_DEPTH_RANGE', '10'))

# Depth frames taken in flight, for the voxel map: a new one each time the
# vehicle has moved this far or turned this much since the last frame kept
# (scans included), sampled every FLIGHT_STRIDE pixels. 飞行中给体素地图取的深度帧：
# 自上一帧（含扫描）以来移动了这么远或转了这么多时取一帧，每隔 FLIGHT_STRIDE 个像素取样。
FLIGHT_STEP = 1.0          # m
FLIGHT_TURN_DEG = 15.0
FLIGHT_STRIDE = 8

COMPASS = ['north', 'northeast', 'east', 'southeast', 'south', 'southwest', 'west', 'northwest']


def compass(bearing_deg: float) -> str:
    return COMPASS[int(((bearing_deg % 360) + 22.5) // 45) % 8]


@dataclass(frozen=True)
class Intrinsics:
    fx: float
    fy: float
    cx: float
    cy: float


def new_viewpoint(last: Optional[Sequence[float]], pose: Sequence[float],
                  step: float = FLIGHT_STEP, turn_deg: float = FLIGHT_TURN_DEG) -> bool:
    """
    Tell whether pose (north, east, height, heading, ...) is a new viewpoint after last.

    New when there is no last one, or the vehicle has moved at least step
    metres or turned at least turn_deg since. 没有上一帧，或者移动了至少 step 米、
    转了至少 turn_deg 度时算新的视点。
    """
    if last is None:
        return True
    if math.dist(last[:3], pose[:3]) >= step:
        return True
    turn = (pose[3] - last[3] + math.pi) % (2 * math.pi) - math.pi
    return abs(math.degrees(turn)) >= turn_deg


def body_to_ned(roll: float, pitch: float, yaw: float) -> np.ndarray:
    """Rotation matrix taking body FRD vectors to NED (PX4 convention, Z-Y-X)."""
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    return np.array([
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp, cp * sr, cp * cr],
    ])


def depth_to_points(depth: np.ndarray, k: Intrinsics,
                    pose: Sequence[float],
                    offset_frd: Tuple[float, float, float] = CAMERA_OFFSET_FRD,
                    stride: int = 4, max_range: float = DEPTH_RANGE,
                    mount: Mount = None) -> np.ndarray:
    """
    Convert a depth image to world points.

    depth: (H, W) metres along the optical axis (as Gazebo and OAK-D give it);
    inf/nan/0 mean no return. pose: (north, east, height, heading[, roll,
    pitch]) of the vehicle, angles in radians. Without roll and pitch the
    camera is taken as level; 1 degree of tilt is ~0.26 m of error at 15 m.
    位姿可以带横滚和俯仰；不带时按水平处理，倾斜 1 度在 15 米处约有 0.26 米误差。
    Returns an (N, 3) array of (north, east, height).
    """
    d = depth[::stride, ::stride].astype(np.float64)
    h, w = d.shape
    v, u = np.mgrid[0:h, 0:w]
    u = u * stride
    v = v * stride
    ok = np.isfinite(d) & (d > 0.05) & (d < max_range)
    d, u, v = d[ok], u[ok], v[ok]
    # Optical frame (x right, y down, z forward) -> camera FRD -> body FRD.
    cam = np.vstack([d, (u - k.cx) / k.fx * d, (v - k.cy) / k.fy * d])
    if mount is not None:
        cam = mount @ cam
    body = cam + np.asarray(offset_frd, dtype=np.float64).reshape(3, 1)
    n0, e0, h0, yaw = pose[:4]
    roll, pitch = (pose[4], pose[5]) if len(pose) >= 6 else (0.0, 0.0)
    ned = body_to_ned(roll, pitch, yaw) @ body
    return np.column_stack([n0 + ned[0], e0 + ned[1], h0 - ned[2]])


def intrinsics_from_fov(width: int, height: int, hfov_rad: float) -> Intrinsics:
    """Pinhole intrinsics of an ideal camera with square pixels (as Gazebo renders)."""
    f = (width / 2) / math.tan(hfov_rad / 2)
    return Intrinsics(f, f, width / 2, height / 2)


# PX4 x500_depth colour camera (OAK-D Lite IMX214 in Gazebo): 1920x1080, hfov 1.204 rad.
RGB_X500_DEPTH = intrinsics_from_fov(1920, 1080, 1.204)
# The gimbal's photo camera is set the same, so that photos compare (sim/vehicle.py).
# 云台照相机设置相同，照片可以比较。
RGB_GIMBAL = RGB_X500_DEPTH


def gimbal_view(pose: Sequence[float], pitch: float, roll: float = 0.0
                ) -> Tuple[Tuple[float, ...], Tuple[float, float, float], np.ndarray]:
    """
    Return (pose, offset_frd, mount) for project() into a photo of the gimbal camera.

    pose: the vehicle's (north, east, height, heading, ...); pitch and roll: the
    camera's, measured by the gimbal, radians (pitch negative below the horizon).
    The gimbal holds the camera at that pitch and roll whatever the body does, and
    turns it with the body's heading (PX4's follow mode). So the camera is placed
    on a level body with the vehicle's heading; the pivot's offset turns with the
    heading only (a body tilted 5 degrees would move it by about a centimetre).

    What follows the heading is the picture's right side, not the way the camera
    points: near straight down, roll and yaw are nearly the same turn, and a tilt of
    0.5 degrees sideways reads as a roll of 10 at 87 degrees down, with a yaw of as much
    against it. Until 2026-12-20 that yaw was taken as 0. In the middle of the picture it
    does not show; 5 m aside it put the part to judge 0.8 to 1.9 m off the gutter, on a
    spruce and on the ground (tree_corner in Gazebo). Now, over the 218 photos from above
    of nine flights, the gutter is within 0.06 m of where it is put.
    云台相机：云台保持测得的俯仰和横滚，航向跟随机体。按水平机体加机体航向放置相机。
    """
    n, e, h, yaw = pose[:4]
    # The yaw that leaves the camera's right side pointing to the body's right.
    turn = math.atan2(math.sin(pitch) * math.sin(roll), math.cos(roll))
    m = body_to_ned(roll, pitch, turn)         # camera FRD -> level body FRD
    off = np.asarray(GIMBAL_PIVOT_FRD) + m @ np.array([GIMBAL_LENS, 0.0, 0.0])
    return (n, e, h, yaw, 0.0, 0.0), (float(off[0]), float(off[1]), float(off[2])), m


def project(points: np.ndarray, k: Intrinsics, pose: Sequence[float],
            offset_frd: Tuple[float, float, float] = CAMERA_OFFSET_FRD,
            mount: Mount = None) -> np.ndarray:
    """
    Project world points (N, 3) into the image: (N, 3) of (u, v, depth).

    The inverse of depth_to_points. depth <= 0 means behind the camera.
    depth_to_points 的逆运算。depth 不大于 0 表示在相机后方。
    """
    p = np.atleast_2d(np.asarray(points, dtype=np.float64))
    n0, e0, h0, yaw = pose[:4]
    roll, pitch = (pose[4], pose[5]) if len(pose) >= 6 else (0.0, 0.0)
    r = body_to_ned(roll, pitch, yaw)
    cam = np.array([n0, e0, -h0]) + r @ np.asarray(offset_frd)
    ned = np.column_stack([p[:, 0], p[:, 1], -p[:, 2]]) - cam
    body = ned @ r              # = (r.T @ ned.T).T
    if mount is not None:
        body = body @ mount     # body FRD -> camera FRD
    fwd, right, down = body[:, 0], body[:, 1], body[:, 2]
    with np.errstate(divide='ignore', invalid='ignore'):
        u = k.cx + k.fx * right / fwd
        v = k.cy + k.fy * down / fwd
    return np.column_stack([u, v, fwd])


# A gutter's inside (docs/PLAN.md M4): the simulated one 0.14 m wide between its back and
# its lip, its bottom 0.13 m below the lip's top; a 5-inch K-style gutter is about 0.13 m
# by 0.11 m. 水槽内部尺寸：仿真的宽 0.14 米、深 0.13 米；5 英寸 K 型水槽约 0.13 乘 0.11 米。
GUTTER_DEPTH = 0.13
GUTTER_WIDTH = 0.14


def channel_bottom_share(camera: Sequence[float], start: Sequence[float],
                         end: Sequence[float], outward: Sequence[float], lip_top: float,
                         depth: float = GUTTER_DEPTH, width: float = GUTTER_WIDTH,
                         along: int = 9, across: int = 16) -> float:
    """
    Return the share (0..1) of a channel's bottom that camera sees over its outer lip.

    The reference implementation of knowledge/skills/channel-bottom-in-view.
    camera (north, east, up) of the lens; start, end (north, east) the stretch of
    the channel's centre line; outward the unit vector across it towards the lip;
    lip_top the lip's top height; depth the bottom below it; width the bottom from
    the lip's inner face to the far side. A point x in from the lip's face is seen
    when the camera is inside the lip's line, or when the line to the camera is
    still above the lip where it crosses it: h * x / (x + d) > depth, with d the
    camera's distance out from the lip's face and h its height above the bottom,
    both square to the channel. Only the lip hides the bottom.
    相机越过外沿能看到的槽底比例。只考虑外沿的遮挡，在垂直于水槽的平面内计算。
    """
    cam = np.asarray(camera, dtype=float)
    a, b = np.asarray(start, dtype=float), np.asarray(end, dtype=float)
    out = np.asarray(outward, dtype=float)
    out = out / (np.linalg.norm(out) or 1.0)
    h = cam[2] - (lip_top - depth)                          # camera above the bottom
    x = np.linspace(0.005, width - 0.005, across)          # in from the lip's face
    seen = []
    for s in np.linspace(0.0, 1.0, along):
        p = a + (b - a) * s
        d = float((cam[:2] - p) @ out) - width / 2          # camera out from the lip's face
        if d <= 0:
            seen.append(np.ones_like(x, dtype=bool))
        elif h <= 0:
            seen.append(np.zeros_like(x, dtype=bool))
        else:
            seen.append(h * x / (x + d) > depth)
    return float(np.mean(seen))


def photo_lens(pose: Sequence[float]) -> Tuple[float, float, float]:
    """Return the lens's (north, east, up) for a photo's pose (6 values, or 8 with the gimbal)."""
    if len(pose) >= 8:
        view, off, _ = gimbal_view(pose[:6], pose[6], pose[7])
        r = body_to_ned(0.0, 0.0, view[3])
    else:
        off = CAMERA_OFFSET_FRD
        r = body_to_ned(pose[4], pose[5], pose[3]) if len(pose) >= 6 else body_to_ned(
            0.0, 0.0, pose[3])
    d = r @ np.asarray(off, dtype=float)
    return (float(pose[0] + d[0]), float(pose[1] + d[1]), float(pose[2] - d[2]))


def photo_project(points: np.ndarray, pose: Sequence[float]) -> np.ndarray:
    """
    Project world points into a photo: (N, 3) of (u, v, depth).

    pose: the vehicle's (north, east, height, heading, roll, pitch) for the
    forward camera; with the gimbal's measured pitch and roll appended (8 values,
    as MissionNode records a gimbal photo) for the gimbal camera.
    位姿 6 个值时按前视相机投影；追加了云台俯仰和横滚（8 个值）时按云台相机。
    """
    if len(pose) >= 8:
        view, off, mount = gimbal_view(pose[:6], pose[6], pose[7])
        return project(points, RGB_GIMBAL, view, off, mount)
    return project(points, RGB_X500_DEPTH, pose)


def depth_rays(depth: np.ndarray, k: Intrinsics, pose: Sequence[float],
               offset_frd: Tuple[float, float, float] = CAMERA_OFFSET_FRD,
               stride: int = 4, max_range: float = DEPTH_RANGE, mount: Mount = None
               ) -> Tuple[Tuple[float, float, float], np.ndarray, np.ndarray]:
    """
    Return the camera position and every sampled ray of a depth image.

    (camera (north, east, height), ends (N, 3), hit (N,)): a ray with a return
    ends at the point it hit; one without (nothing within max_range) ends at
    max_range along its direction, and the space it crossed is just as empty.
    返回相机位置和每条射线：有回波的终点是击中点；没有回波的终点取最大量程处，
    它经过的空间同样是空的。
    """
    d = depth[::stride, ::stride].astype(np.float64)
    h, w = d.shape
    v, u = np.mgrid[0:h, 0:w]
    u, v = u.ravel() * stride, v.ravel() * stride
    d = d.ravel()
    hit = np.isfinite(d) & (d > 0.05) & (d < max_range)
    x, y = (u - k.cx) / k.fx, (v - k.cy) / k.fy
    # Rays without a return: as far as max_range along the ray (z-depth = range / norm).
    norm = np.sqrt(1 + x * x + y * y)
    d = np.where(hit, d, max_range / norm)
    cam = np.vstack([d, x * d, y * d])
    if mount is not None:
        cam = mount @ cam
    body = cam + np.asarray(offset_frd, dtype=np.float64).reshape(3, 1)
    n0, e0, h0, yaw = pose[:4]
    roll, pitch = (pose[4], pose[5]) if len(pose) >= 6 else (0.0, 0.0)
    r = body_to_ned(roll, pitch, yaw)
    ned = r @ body
    cam = r @ np.array(offset_frd)
    ends = np.column_stack([n0 + ned[0], e0 + ned[1], h0 - ned[2]])
    return (n0 + cam[0], e0 + cam[1], h0 - cam[2]), ends, hit


@dataclass
class Eave:
    """One eave edge of the roof, where a gutter hangs."""

    name: str                       # e.g. "south gutter", by the side it faces
    start: Tuple[float, float]      # (north, east)
    end: Tuple[float, float]
    height: float                   # m, roof edge / gutter top
    side_bearing_deg: float         # compass bearing pointing away from the house

    @property
    def length(self) -> float:
        return math.dist(self.start, self.end)

    def point(self, t: float) -> Tuple[float, float]:
        """Point at fraction t (0..1) along the eave."""
        return (self.start[0] + t * (self.end[0] - self.start[0]),
                self.start[1] + t * (self.end[1] - self.start[1]))

    @property
    def outward(self) -> Tuple[float, float]:
        b = math.radians(self.side_bearing_deg)
        return math.cos(b), math.sin(b)


def _extent(x: np.ndarray, lo: float = 0.5, hi: float = 99.5) -> Tuple[float, float]:
    return float(np.percentile(x, lo)), float(np.percentile(x, hi))


def _best_angle(xy: np.ndarray, walls: Optional[np.ndarray] = None,
                nearly: float = 0.05, apart_deg: float = 20.0) -> float:
    """
    Angle (rad, 0..pi/2) of the minimum-area bounding rectangle, robust to outliers.

    A building seen only round its nearest corner is nearly a right triangle, two walls
    and the edge of the view. Its smallest rectangle lies along the walls or along the
    view's edge, at the same area, and noise chose between them: twice in Gazebo the
    owner's house was fitted 40 deg off its walls, the takeoff point inside it, and the
    overview photo faced away from the house (2026-12-10). So when the smallest area at
    least apart_deg from the smallest is at most `nearly` larger, walls, if given (points
    of the outline known to be walls), choose between the two: the one whose sides lie
    nearer them. They only choose: seen from the takeoff point the walls lay 5 to 6 deg
    off their true line, and left to set the angle they turned the rectangle that much
    off later in the flight too, where the area alone kept it within 2 deg.
    """
    def sides(a, pts):
        c, s = math.cos(a), math.sin(a)
        return pts[:, 0] * c + pts[:, 1] * s, -pts[:, 0] * s + pts[:, 1] * c

    def area(a):
        u, v = sides(a, xy)
        u0, u1 = _extent(u)
        v0, v1 = _extent(v)
        return (u1 - u0) * (v1 - v0)

    def off(a):
        """Median distance from the walls to the rectangle's nearest side."""
        u, v = sides(a, xy)
        (u0, u1), (v0, v1) = _extent(u), _extent(v)
        wu, wv = sides(a, walls)
        return float(np.median(np.minimum.reduce(
            [np.abs(wu - u0), np.abs(wu - u1), np.abs(wv - v0), np.abs(wv - v1)])))
    coarse = np.radians(np.arange(0.0, 90.0, 1.0))
    areas = np.array([area(a) for a in coarse])
    a0 = coarse[int(np.argmin(areas))]
    if walls is not None and len(walls):
        d = np.abs(coarse - a0) % (math.pi / 2)
        far = np.minimum(d, math.pi / 2 - d) >= math.radians(apart_deg)
        a1 = coarse[far][int(np.argmin(areas[far]))]
        if areas[far].min() <= areas.min() * (1.0 + nearly) and off(a1) < off(a0):
            a0 = a1
    fine = a0 + np.radians(np.arange(-1.0, 1.01, 0.1))
    return float(min(fine, key=area)) % (math.pi / 2)


Point2 = Tuple[float, float]


def segment_eave(eave: Eave, segments: int) -> List[Tuple[Point2, Point2]]:
    """Split an eave into equal parts; returns [(start, end), ...]."""
    return [(eave.point(i / segments), eave.point((i + 1) / segments))
            for i in range(segments)]


def segments_for(eave: Eave, max_length: float) -> int:
    return max(1, int(math.ceil(eave.length / max_length - 1e-6)))


def merge(clouds: Sequence[np.ndarray]) -> Optional[np.ndarray]:
    clouds = [c for c in clouds if c is not None and len(c)]
    return np.vstack(clouds) if clouds else None
