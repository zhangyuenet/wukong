#!/usr/bin/env python3
# Copyright 2026 Yue Zhang
# SPDX-License-Identifier: Apache-2.0
"""
A tiny depth camera for generated worlds: ray casting in numpy, no Gazebo.

Reads the static models of a world SDF (boxes and OBJ meshes, as sim/scenario.py
writes them), and renders depth images like the drone's OAK-D sees them,
occlusion included. For developing and unit-testing perception in seconds;
the real simulator still has the final word.
用 numpy 光线投射渲染深度图，不需要 Gazebo；用于快速开发和测试感知算法。

Trees (models named TREE_PREFIX..., sim/trees.py) are hundreds of boxes each:
as triangles they would make every render many times slower, so they are
loaded as boxes (load_boxes) and hit with a slab test, and load_triangles
leaves them out. 树由几百个方块组成，作为三角形会让渲染慢很多倍，所以单独作为方块
读入，用平板法求交；load_triangles 不包括它们。

Each frame tries its rays only on the parts some of them can reach (in_view): the
same image as trying every part, several times faster in a large scene.

    python3 sim/raycast.py sim/generated/two_storey/wukong_two_storey.sdf --survey out.npz
"""

import argparse
import math
import re
import sys
from typing import Dict, List, Optional, Sequence, Tuple
import xml.etree.ElementTree as ET

import numpy as np

# OAK-D Lite depth in Gazebo: 640x480, hfov 1.274 rad, 0.2..19.1 m.
DEPTH_W, DEPTH_H, DEPTH_HFOV, DEPTH_FAR = 640, 480, 1.274, 19.1
CAMERA_OFFSET_FRD = (0.132, 0.0, -0.26)

_BOX_TRIS = np.array([  # unit cube corners (+-0.5), 12 triangles
    [0, 1, 2], [0, 2, 3], [4, 6, 5], [4, 7, 6], [0, 4, 5], [0, 5, 1],
    [1, 5, 6], [1, 6, 2], [2, 6, 7], [2, 7, 3], [3, 7, 4], [3, 4, 0]])
_BOX_V = np.array([[-.5, -.5, -.5], [.5, -.5, -.5], [.5, .5, -.5], [-.5, .5, -.5],
                   [-.5, -.5, .5], [.5, -.5, .5], [.5, .5, .5], [-.5, .5, .5]])
TREE_PREFIX = 'tree_'      # models loaded as boxes, not triangles


def _rot(roll, pitch, yaw):
    cr, sr, cp, sp, cy, sy = (math.cos(roll), math.sin(roll), math.cos(pitch),
                              math.sin(pitch), math.cos(yaw), math.sin(yaw))
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def load_triangles(world_sdf: str, skip_debris: bool = False) -> np.ndarray:
    """All visual triangles of static models but trees, in ENU world coordinates: (T, 3, 3)."""
    tris = list(load_models(world_sdf, skip_debris).values())
    return np.concatenate(tris) if tris else np.zeros((0, 3, 3))


def load_models(world_sdf: str, skip_debris: bool = False) -> Dict[str, np.ndarray]:
    """Return the triangles of load_triangles by the model they belong to, in its order."""
    root = ET.parse(world_sdf).getroot()
    out: Dict[str, np.ndarray] = {}
    for model in root.iter('model'):
        tris: List[np.ndarray] = []
        if model.findtext('static', '').strip() != 'true':
            continue
        if model.get('name') == 'ground_plane' or model.get('name', '').startswith(TREE_PREFIX):
            continue
        mpose = np.array([float(v) for v in (model.findtext('pose') or '0 0 0 0 0 0').split()])
        mr = _rot(*mpose[3:])
        for vis in model.iter('visual'):
            if skip_debris and vis.get('name', '').startswith('debris'):
                continue
            pose = np.array([float(v) for v in (vis.findtext('pose') or '0 0 0 0 0 0').split()])
            r = _rot(*pose[3:])
            box = vis.find('geometry/box/size')
            mesh = vis.find('geometry/mesh/uri')
            if box is not None:
                size = np.array([float(v) for v in box.text.split()])
                v = (_BOX_V * size) @ r.T + pose[:3]
                t = v[_BOX_TRIS]
            elif mesh is not None:
                path = re.sub(r'^file://', '', mesh.text.strip())
                verts, faces = [], []
                with open(path, encoding='utf-8') as f:
                    for line in f:
                        if line.startswith('v '):
                            verts.append([float(x) for x in line.split()[1:4]])
                        elif line.startswith('f '):
                            faces.append([int(x.split('/')[0]) - 1 for x in line.split()[1:4]])
                v = np.array(verts) @ r.T + pose[:3]
                t = v[np.array(faces)]
            else:
                continue
            tris.append(t @ mr.T + mpose[:3])
        if tris:
            name = model.get('name', '')
            out[name if name not in out else f'{name} {len(out)}'] = np.concatenate(tris)
    return out


def hit_triangles(o: np.ndarray, d: np.ndarray, tris: np.ndarray) -> np.ndarray:
    """Distance along each ray (origin o (3,), directions d (R,3)) to the first triangle; inf."""
    best = np.full(len(d), np.inf)
    # Moller-Trumbore, chunked over triangles. 分块计算，控制内存。
    for i in range(0, len(tris), 256):
        t = tris[i:i + 256]
        e1, e2 = t[:, 1] - t[:, 0], t[:, 2] - t[:, 0]
        p = np.cross(d[:, None, :], e2[None, :, :])
        det = np.einsum('rtk,tk->rt', p, e1)
        ok = np.abs(det) > 1e-12
        inv = np.where(ok, 1.0 / np.where(ok, det, 1.0), 0.0)
        s = o - t[:, 0]
        uu = np.einsum('rtk,tk->rt', p, s) * inv
        q = np.cross(s, e1)
        vv = (d @ q.T) * inv
        tt = (e2 * q).sum(1)[None, :] * inv
        hit = ok & (uu >= 0) & (vv >= 0) & (uu + vv <= 1) & (tt > 1e-6)
        tt = np.where(hit, tt, np.inf).min(1)
        best = np.minimum(best, tt)
    return best


def _seg_dist(p, a, b):
    """Distances from points p (P,3) to segments a->b (T,3): (P,T)."""
    ab = b - a
    t = np.einsum('ptk,tk->pt', p[:, None, :] - a[None], ab) / np.maximum(
        np.einsum('tk,tk->t', ab, ab), 1e-12)
    t = np.clip(t, 0.0, 1.0)
    return np.linalg.norm(p[:, None, :] - (a[None] + t[..., None] * ab[None]), axis=2)


def mesh_distance(points: np.ndarray, tris: np.ndarray) -> np.ndarray:
    """
    Distance from each point (P,3) to the nearest triangle of tris (T,3,3).

    A triangle with no area (a box drawn 0 m wide has such faces) is measured by its
    edges: it has no plane, and every point used to fall "inside" it, at 0 m (the
    owner's scene, 2026-12-11: every viewpoint 0 m from the buildings).
    """
    a, b, c = tris[:, 0], tris[:, 1], tris[:, 2]
    n = np.cross(b - a, c - a)
    area = np.linalg.norm(n, axis=1, keepdims=True)
    n /= np.maximum(area, 1e-12)
    rel = points[:, None, :] - a[None]
    h = np.einsum('ptk,tk->pt', rel, n)                       # signed height over the plane
    q = points[:, None, :] - h[..., None] * n[None]          # projection onto the plane
    inside = np.broadcast_to(area[:, 0] > 1e-12, h.shape).copy()
    for u, v in ((a, b), (b, c), (c, a)):
        side = np.einsum('ptk,tk->pt', np.cross(v - u, q - u[None]), n)
        inside &= side >= -1e-9
    d = np.where(inside, np.abs(h), np.inf)
    for u, v in ((a, b), (b, c), (c, a)):
        d = np.minimum(d, _seg_dist(points, u, v))
    return d.min(axis=1)


Boxes = Tuple[np.ndarray, np.ndarray, np.ndarray]   # centres (B,3), half sizes (B,3), axes (B,3,3)


def boxes_from(rows: Sequence[Sequence[float]]) -> Boxes:
    """
    Boxes from rows (x, y, z, roll, pitch, yaw, size x, size y, size z), SDF style, ENU.

    Returns centres, half sizes and rotation matrices (columns: the box's axes).
    """
    a = np.asarray(rows, dtype=float).reshape(-1, 9)
    rots = np.array([_rot(*r[3:6]) for r in a]) if len(a) else np.zeros((0, 3, 3))
    return a[:, :3].copy(), a[:, 6:9] / 2.0, rots


def load_boxes(world_sdf: str, prefix: str = TREE_PREFIX) -> Boxes:
    """Return the visual boxes of the static models whose names start with prefix (ENU)."""
    root = ET.parse(world_sdf).getroot()
    rows = []
    for model in root.iter('model'):
        if not model.get('name', '').startswith(prefix):
            continue
        mpose = np.array([float(v) for v in (model.findtext('pose') or '0 0 0 0 0 0').split()])
        if np.any(mpose):
            raise ValueError(f'model {model.get("name")}: boxes are read in world '
                             'coordinates, so its pose must be zero')
        for vis in model.iter('visual'):
            box = vis.find('geometry/box/size')
            if box is None:
                continue
            pose = [float(v) for v in (vis.findtext('pose') or '0 0 0 0 0 0').split()]
            rows.append(pose + [float(v) for v in box.text.split()])
    return boxes_from(rows)


def box_triangles(boxes: Boxes) -> np.ndarray:
    """Return the boxes as triangles (T, 3, 3), for code that needs the whole world as a mesh."""
    c, h, r = boxes
    if len(c) == 0:
        return np.zeros((0, 3, 3))
    v = np.einsum('bkj,bvj->bvk', r, _BOX_V[None] * 2 * h[:, None, :]) + c[:, None, :]
    return v[:, _BOX_TRIS].reshape(-1, 3, 3)


def hit_boxes(o: np.ndarray, d: np.ndarray, boxes: Boxes, chunk: int = 64) -> np.ndarray:
    """Distance along each ray (origin o (3,), directions d (R,3)) to the first box hit; inf."""
    c, h, r = boxes
    best = np.full(len(d), np.inf)
    for i in range(0, len(c), chunk):
        cc, hh, rr = c[i:i + chunk], h[i:i + chunk], r[i:i + chunk]
        ol = np.einsum('bkj,bk->bj', rr, o[None] - cc)          # origin in each box frame
        dl = np.einsum('bkj,rk->rbj', rr, d)                     # directions in box frames
        with np.errstate(divide='ignore', invalid='ignore'):
            inv = 1.0 / dl
            t1 = (-hh[None] - ol[None]) * inv
            t2 = (hh[None] - ol[None]) * inv
        lo = np.nan_to_num(np.minimum(t1, t2), nan=-np.inf).max(axis=2)
        hi = np.nan_to_num(np.maximum(t1, t2), nan=np.inf).min(axis=2)
        t = np.where(lo > 1e-6, lo, hi)
        ok = (hi >= np.maximum(lo, 0.0)) & (t > 1e-6)
        best = np.minimum(best, np.where(ok, t, np.inf).min(axis=1))
    return best


def box_distance(points: np.ndarray, boxes: Boxes) -> np.ndarray:
    """Distance from each point (P,3) to the nearest box (0 inside one); inf without boxes."""
    c, h, r = boxes
    if len(c) == 0:
        return np.full(len(points), np.inf)
    pl = np.einsum('bkj,pbk->pbj', r, points[:, None, :] - c[None])
    q = np.maximum(np.abs(pl) - h[None], 0.0)
    return np.linalg.norm(q, axis=2).min(axis=1)


def in_view(centres: np.ndarray, radii: np.ndarray, o: np.ndarray, d: np.ndarray,
            far: float) -> np.ndarray:
    """
    Which spheres (centres (N,3), radii (N,)) a ray of d (R,3) from o can hit before far.

    A ray's hit at t is t |d| m away, so a sphere further than far times the longest
    ray hits none in range; and the rays all lie within some angle of their mean
    direction, so a sphere more than that angle away from it, by the angle the sphere
    spans seen from o, lies outside all of them.
    Conservative: some spheres it keeps no ray hits, and none it drops does.
    """
    lengths = np.linalg.norm(d, axis=1)
    units = d / lengths[:, None]
    axis = units.mean(axis=0)
    axis /= np.linalg.norm(axis)
    half = math.acos(float(np.clip((units @ axis).min(), -1.0, 1.0)))
    v = centres - o
    dist = np.linalg.norm(v, axis=1)
    near = dist - radii <= far * lengths.max() + 1e-6
    with np.errstate(divide='ignore', invalid='ignore'):
        off = np.arccos(np.clip(v @ axis / dist, -1.0, 1.0))
        spans = np.arcsin(np.clip(radii / dist, 0.0, 1.0))
    return near & ((dist <= radii) | (off - spans <= half + 1e-6))


def render_depth(tris: np.ndarray, pose: Sequence[float], stride: int = 4,
                 width: int = DEPTH_W, height: int = DEPTH_H, hfov: float = DEPTH_HFOV,
                 far: float = DEPTH_FAR, boxes: Optional[Boxes] = None,
                 offset_frd: Sequence[float] = CAMERA_OFFSET_FRD,
                 mount: Optional[np.ndarray] = None) -> np.ndarray:
    """
    Depth image (metres along the optical axis, inf = nothing) seen from pose.

    pose: (north, east, height, heading[, roll, pitch]) of the vehicle, as the
    drone's perception uses it. Only every `stride`-th pixel is cast; the result
    is full size with the other pixels set to inf (depth_to_points with the same
    stride reads exactly the cast pixels). Ground (z = 0) is included.
    offset_frd, mount: the camera's place and mount (geometry; the forward
    camera by default, DOWN_OFFSET_FRD and DOWN_MOUNT for the down-looking one).
    """
    f = (width / 2) / math.tan(hfov / 2)
    n0, e0, h0, yaw = pose[:4]
    roll, pitch = (pose[4], pose[5]) if len(pose) >= 6 else (0.0, 0.0)
    r_ned = _rot(roll, pitch, yaw)                      # body FRD -> NED
    cam_ned = np.array([n0, e0, -h0]) + r_ned @ np.asarray(offset_frd, dtype=float)
    v, u = np.mgrid[0:height:stride, 0:width:stride]
    cam = np.stack([np.ones_like(u, float), (u - width / 2) / f, (v - height / 2) / f], -1)
    body = cam.reshape(-1, 3) if mount is None else cam.reshape(-1, 3) @ np.asarray(mount).T
    d_ned = body @ r_ned.T                             # ray directions, z-depth = 1 per unit
    # NED -> ENU for ray casting against the world triangles.
    o = np.array([cam_ned[1], cam_ned[0], -cam_ned[2]])
    d = np.column_stack([d_ned[:, 1], d_ned[:, 0], -d_ned[:, 2]])
    best = np.full(len(d), np.inf)
    # Ground plane z = 0.
    with np.errstate(divide='ignore', invalid='ignore'):
        tg = -o[2] / d[:, 2]
    best = np.where((tg > 0), tg, best)
    # Only what some ray can reach is tried: each ray's depth is the least of its hits
    # on each part alone, so leaving out parts no ray hits in range changes no pixel,
    # and a frame of a large scene is several times faster (2026-12-15: the offline
    # check spent 86-93% of its time here, on every part of the scene).
    if len(tris):
        centres = tris.mean(axis=1)
        tris = tris[in_view(centres, np.linalg.norm(tris - centres[:, None], axis=2).max(axis=1),
                            o, d, far)]
    best = np.minimum(best, hit_triangles(o, d, tris))
    if boxes is not None and len(boxes[0]):
        c, h, r = boxes
        keep = in_view(c, np.linalg.norm(h, axis=1), o, d, far)
        best = np.minimum(best, hit_boxes(o, d, (c[keep], h[keep], r[keep])))
    best[(best > far) | (best < 0.2)] = np.inf
    out = np.full((height, width), np.inf, np.float32)
    out[::stride, ::stride] = best.reshape(v.shape).astype(np.float32)
    return out


def main(argv: Optional[List[str]] = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    ap.add_argument('world')
    ap.add_argument('--pose', nargs='+', type=float, default=[0, 0, 5, 0],
                    help='north east height heading_deg')
    ap.add_argument('--png', default=None, help='save a depth picture')
    args = ap.parse_args(argv)
    tris = load_triangles(args.world)
    boxes = load_boxes(args.world)
    p = list(args.pose)
    p[3] = math.radians(p[3])
    import time
    t0 = time.time()
    depth = render_depth(tris, p, stride=4, boxes=boxes)
    print(f'{len(tris)} triangles, {len(boxes[0])} boxes, rendered in {time.time() - t0:.2f}s, '
          f'{np.isfinite(depth).sum()} hits')
    if args.png:
        from PIL import Image
        d = depth[::4, ::4]
        img = np.where(np.isfinite(d), 255 - np.clip(d / DEPTH_FAR * 255, 0, 255), 0)
        Image.fromarray(img.astype(np.uint8)).resize((640, 480)).save(args.png)
    return 0


if __name__ == '__main__':
    sys.exit(main())
