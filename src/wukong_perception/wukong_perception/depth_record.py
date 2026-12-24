# Copyright 2026 Yue Zhang
# SPDX-License-Identifier: Apache-2.0
"""
The depth behind every frame a flight converted, to convert it again offline.

A decision in flight depends on what the depth camera saw up to then: the scans
and the frames taken in flight for the voxel map, including the rays that came
back with nothing (they are what proves space free). The points kept after a run
are not enough to make the same decision again. A DepthRecord keeps, for each
frame converted, the pixels the conversion read (every stride-th one), the
pose it was converted with, and whether it may count space free; and, for each
time the voxel map took frames, which ones. Converted again with the same
functions, the frames give the same points and rays, to the bit.
飞行中的决策取决于深度相机到那时看到的一切：扫描、飞行中给体素地图的帧，以及没有回波
的射线（它们才证明空间为空）。运行后保留的点不足以重做同样的决策。DepthRecord 为每一帧
记下转换时读到的像素（每隔 stride 取一个）、转换用的位姿、能否计为空，以及体素地图每次
取走了哪几帧。用同样的函数再转换一次，得到的点和射线逐位相同。

Size: about 19 kB a frame in flight and 77 kB a scan before compression.
大小：压缩前飞行中每帧约 19 kB，每次扫描约 77 kB。
"""

from dataclasses import dataclass
from typing import List, Optional, Sequence, Tuple

import numpy as np

from . import geometry
from .geometry import DEPTH_CAMERAS, depth_rays, depth_to_points, Intrinsics

SCAN, FLIGHT = 'scan', 'flight'


@dataclass
class Frame:
    """One depth frame as converted: the pixels read, and how."""

    kind: str                       # SCAN or FLIGHT
    label: str                      # the scan's label; '' in flight
    stride: int
    depth: np.ndarray               # every stride-th pixel, float32
    shape: Tuple[int, int]          # of the whole image
    k: Intrinsics
    pose: Tuple[float, ...]         # converted with
    free: bool                      # may count space free (the pose of the image time)
    camera: str = 'forward'         # which depth camera (geometry.DEPTH_CAMERAS)

    def image(self) -> np.ndarray:
        """Return a whole image with the recorded pixels where the conversion reads them."""
        full = np.full(self.shape, np.nan, np.float32)
        full[::self.stride, ::self.stride] = self.depth
        return full

    def rays(self) -> Tuple[Tuple[float, float, float], np.ndarray, np.ndarray]:
        """Return (camera, ray ends as float32, hit), as the camera gave them."""
        offset, mount = DEPTH_CAMERAS[self.camera]
        cam, ends, hit = depth_rays(self.image(), self.k, self.pose, offset, stride=self.stride,
                                    mount=mount)
        return cam, ends.astype(np.float32), hit

    def points(self) -> np.ndarray:
        """Return the scan's points, as the camera gave them."""
        offset, mount = DEPTH_CAMERAS[self.camera]
        return depth_to_points(self.image(), self.k, self.pose, offset, stride=self.stride,
                               mount=mount)


class DepthRecord:
    """Every frame converted, in order, and which the voxel map took each time."""

    def __init__(self, depth_range: Optional[float] = None) -> None:
        # Readings beyond the depth range are dropped as the frame is converted:
        # converted again, it must be with the same range. 转换时丢掉量程以外的读数：
        # 再转换时必须用同样的量程。
        self.depth_range = geometry.DEPTH_RANGE if depth_range is None else depth_range
        self.frames: List[Frame] = []
        self.taken: List[List[int]] = []
        # Frames also go into the map between decisions (the keeper's rounds): those
        # takes are noted with the next decision's, which finds them all in the map.
        self.between = False
        self._since: List[int] = []

    def add(self, kind: str, label: str, depth: np.ndarray, stride: int, k: Intrinsics,
            pose: Sequence[float], free: bool, camera: str = 'forward') -> int:
        """Keep the pixels of depth a conversion with stride reads; return the frame's number."""
        if camera not in DEPTH_CAMERAS:
            raise ValueError(f'unknown depth camera {camera!r}')
        self.frames.append(Frame(kind, label, stride,
                                 np.array(depth[::stride, ::stride], dtype=np.float32),
                                 (int(depth.shape[0]), int(depth.shape[1])), k,
                                 tuple(float(v) for v in pose), bool(free), camera))
        return len(self.frames) - 1

    def took(self, numbers: Sequence[int]) -> None:
        """Note the frames one take_frames() returned (while between: with the next)."""
        self._since += [int(n) for n in numbers]
        if not self.between:
            self.taken.append(self._since)
            self._since = []

    def check_range(self) -> None:
        """Raise ValueError unless this process converts with the record's depth range."""
        if abs(geometry.DEPTH_RANGE - self.depth_range) > 1e-9:
            raise ValueError(f'recorded with a {self.depth_range:g} m depth range, converted '
                             f'here with {geometry.DEPTH_RANGE:g} m: set WUKONG_DEPTH_RANGE='
                             f'{self.depth_range:g}')

    def save(self, path: str) -> None:
        """Write the record to path (.npz), compressed."""
        arrays = {f'depth{i:04d}': f.depth for i, f in enumerate(self.frames)}
        poses = np.full((len(self.frames), 6), np.nan)
        for i, f in enumerate(self.frames):
            poses[i, :len(f.pose)] = f.pose
        lengths = np.array([len(t) for t in self.taken], dtype=np.int64)
        flat = np.array([n for t in self.taken for n in t], dtype=np.int64)
        np.savez_compressed(
            path, depth_range=self.depth_range,
            kind=np.array([f.kind for f in self.frames]),
            label=np.array([f.label for f in self.frames]),
            stride=np.array([f.stride for f in self.frames], dtype=np.int64),
            shape=np.array([f.shape for f in self.frames], dtype=np.int64).reshape(-1, 2),
            k=np.array([(f.k.fx, f.k.fy, f.k.cx, f.k.cy) for f in self.frames]).reshape(-1, 4),
            pose=poses, pose_len=np.array([len(f.pose) for f in self.frames], dtype=np.int64),
            free=np.array([f.free for f in self.frames], dtype=bool),
            camera=np.array([f.camera for f in self.frames]),
            taken_lengths=lengths, taken=flat, **arrays)

    @classmethod
    def load(cls, path: str) -> 'DepthRecord':
        with np.load(path) as z:
            rec = cls(float(z['depth_range']))
            # Records from before the down camera hold the forward camera's frames only.
            # 有下视相机之前的记录只有前视相机的帧。
            cameras = z['camera'] if 'camera' in z.files else ['forward'] * len(z['kind'])
            for i in range(len(z['kind'])):
                n = int(z['pose_len'][i])
                rec.frames.append(Frame(str(z['kind'][i]), str(z['label'][i]),
                                        int(z['stride'][i]), z[f'depth{i:04d}'],
                                        (int(z['shape'][i][0]), int(z['shape'][i][1])),
                                        Intrinsics(*(float(v) for v in z['k'][i])),
                                        tuple(float(v) for v in z['pose'][i][:n]),
                                        bool(z['free'][i]), str(cameras[i])))
            ends = np.cumsum(z['taken_lengths'])
            flat = [int(n) for n in z['taken']]
            rec.taken = [flat[e - m:e] for e, m in zip(ends, z['taken_lengths'])]
        return rec
