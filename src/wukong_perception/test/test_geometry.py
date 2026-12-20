# Copyright 2026 Yue Zhang
# SPDX-License-Identifier: Apache-2.0
"""Geometry tests with synthetic depth images and point clouds."""

import math
import os
import subprocess
import sys

import numpy as np
import pytest

from wukong_perception.geometry import (compass, depth_range_from, depth_to_points, Eave,
                                        Intrinsics, segment_eave, segments_for)

K = Intrinsics(432.5, 432.5, 320.0, 240.0)


def test_depth_to_points_flat_wall_ahead():
    # Facing east (heading 90 deg) from (0, 0, 5): a wall 8 m ahead fills the view.
    depth = np.full((480, 640), 8.0, np.float32)
    pts = depth_to_points(depth, K, (0.0, 0.0, 5.0, math.pi / 2), stride=8)
    assert np.allclose(pts[:, 1], 8.0 + 0.132)           # east = range + camera offset
    centre = pts[np.argmin(np.abs(pts[:, 0]) + np.abs(pts[:, 2] - 5.26))]
    assert centre[2] == pytest.approx(5.26, abs=0.15)    # camera 0.26 m above the body
    # The top rows of the image are higher up. 图像上方对应更高的点。
    assert pts[:, 2].max() > 8 and pts[:, 2].min() < 2


@pytest.mark.parametrize('setting, depth_range, kept', [
    (None, 10.0, 0),              # the default since 2026-11-30 drops a reading at 12 m
    ('18.5', 18.5, 100),          # the range before keeps it
])
def test_the_depth_range_is_10_m_unless_set(setting, depth_range, kept):
    # A fresh interpreter: DEPTH_RANGE is read once, as the module loads.
    # 新开一个解释器：DEPTH_RANGE 只在加载模块时读取一次。
    env = {k: v for k, v in os.environ.items() if k != 'WUKONG_DEPTH_RANGE'}
    if setting is not None:
        env['WUKONG_DEPTH_RANGE'] = setting
    probe = ('import numpy as np; from wukong_perception import geometry as g; '
             'd = np.full((40, 40), 12.0, np.float32); '
             'k = g.Intrinsics(30.0, 30.0, 20.0, 20.0); '
             'print(g.DEPTH_RANGE, len(g.depth_to_points(d, k, (0, 0, 3, 0), stride=4)))')
    out = subprocess.run([sys.executable, '-c', probe], env=env, capture_output=True,
                         text=True, check=True).stdout.split()
    assert float(out[0]) == depth_range and int(out[1]) == kept


def test_depth_to_points_drops_missing_and_far():
    depth = np.full((480, 640), np.inf, np.float32)
    depth[:10, :10] = 25.0          # beyond max_range
    depth[-10:, -10:] = 5.0
    pts = depth_to_points(depth, K, (0.0, 0.0, 3.0, 0.0), stride=2)
    assert len(pts) == 25 and np.all(pts[:, 0] > 5.0)


def synthetic_house(center=(15.0, 0.0), bearing=90.0, length=10.0, depth=8.0, wall=3.0,
                    pitch=30.0, over=0.5, step=0.15, sides='all', noise=0.0, seed=0):
    """Points on walls, both roof slopes and gutters of a gabled house (north, east, height)."""
    rng = np.random.default_rng(seed)
    t = math.tan(math.radians(pitch))
    hd = depth / 2
    pts = []
    # Walls (model frame: x along the ridge, y across). 墙面。
    for x in np.arange(-length / 2, length / 2, step):
        for z in np.arange(0, wall, step):
            pts += [(x, hd, z), (x, -hd, z)]
    for y in np.arange(-hd, hd, step):
        for z in np.arange(0, wall + (hd - abs(y)) * t, step):
            pts += [(length / 2, y, z), (-length / 2, y, z)]
    # Roof slopes, with overhang. 屋面。
    for x in np.arange(-length / 2 - over, length / 2 + over, step):
        for y in np.arange(-hd - over, hd + over, step):
            pts.append((x, y, wall + (hd - abs(y)) * t))
    # Gutters just outside the eaves. 水槽。
    gy = hd + over + 0.08
    for x in np.arange(-length / 2 - over, length / 2 + over, step / 2):
        for dy in (-0.08, 0.0, 0.08):
            pts += [(x, gy + dy, wall - over * t), (x, -gy - dy, wall - over * t)]
    p = np.array(pts)
    if sides != 'all':        # keep only what a viewer on that model side would see
        p = p[(p[:, 1] < 0.5) if sides == '-y' else (p[:, 1] > -0.5)]
    yaw = math.radians(90 - bearing)    # model x in ENU
    e = p[:, 0] * math.cos(yaw) - p[:, 1] * math.sin(yaw)
    n = p[:, 0] * math.sin(yaw) + p[:, 1] * math.cos(yaw)
    out = np.column_stack([center[0] + n, center[1] + e, p[:, 2]])
    ground = np.column_stack([rng.uniform(0, 30, 3000), rng.uniform(-15, 15, 3000),
                              np.zeros(3000)])
    out = np.vstack([out, ground])
    return out + rng.normal(0, noise, out.shape) if noise else out


def test_segments():
    south = Eave('south gutter', (10.42, -5.5), (10.42, 5.5), 2.7, 180.0)
    n = segments_for(south, 3.0)
    assert n == 4
    segs = segment_eave(south, n)
    assert segs[0][0] == pytest.approx(south.start)
    assert segs[-1][1] == pytest.approx(south.end)


def test_compass():
    assert compass(0) == 'north' and compass(350) == 'north'
    assert compass(135) == 'southeast' and compass(-90) == 'west'


def test_tilt_is_compensated():
    # Nose 5 deg down: a level camera model would put the far ground too high.
    # Synthesize the depth a tilted camera sees of flat ground 4.5 m below.
    pitch = math.radians(-5.0)
    h, w = 480, 640
    v, _ = np.mgrid[0:h, 0:w]
    y = (v - K.cy) / K.fy         # optical down per unit depth
    # Ray in body FRD (fwd=1, right, down=y), rotated by pitch into the level frame;
    # with no roll the sideways part does not change the height.
    down_level = -math.sin(pitch) * 1.0 + math.cos(pitch) * y
    cam_h = 4.5 + 0.26
    with np.errstate(divide='ignore', invalid='ignore'):
        depth = np.where(down_level > 0.02, cam_h / down_level, np.inf).astype(np.float32)
    level = depth_to_points(depth, K, (0, 0, 4.5, 0.0), offset_frd=(0, 0, -0.26))
    tilted = depth_to_points(depth, K, (0, 0, 4.5, 0.0, 0.0, pitch), offset_frd=(0, 0, -0.26))
    assert np.abs(tilted[:, 2]).max() < 0.05
    assert np.abs(level[:, 2]).max() > 0.5


def test_project_is_the_inverse_of_depth_to_points():
    from wukong_perception.geometry import project
    pose = (3.0, -2.0, 4.5, 0.7, 0.02, -0.03)
    depth = np.full((480, 640), 8.0, np.float32)
    pts = depth_to_points(depth, K, pose, stride=40)
    uvd = project(pts, K, pose)
    v, u = np.mgrid[0:480:40, 0:640:40]
    assert uvd[:, 0] == pytest.approx(u.ravel(), abs=1e-6)
    assert uvd[:, 1] == pytest.approx(v.ravel(), abs=1e-6)
    assert uvd[:, 2] == pytest.approx(8.0, abs=1e-6)


def test_the_down_camera_sees_the_ground_below_with_the_nose_to_the_right():
    # Heading east, 6 m up over flat ground: every point is on the ground, under
    # the camera; the image's right lies east (the nose), its bottom south (the
    # body's right). 朝东、离地 6 米：所有点都在相机正下方的地面上；图像右侧朝东，下方朝南。
    from wukong_perception.geometry import DOWN_MOUNT, DOWN_OFFSET_FRD, project
    pose = (10.0, 20.0, 6.0, math.pi / 2)
    cam_h = 6.0 - DOWN_OFFSET_FRD[2]

    def ground(rows=slice(None), cols=slice(None)):
        depth = np.full((480, 640), np.nan, np.float32)
        depth[rows, cols] = cam_h
        return depth_to_points(depth, K, pose, offset_frd=DOWN_OFFSET_FRD, stride=40,
                               mount=DOWN_MOUNT)

    pts = ground()
    assert np.abs(pts[:, 2]).max() < 1e-5
    from wukong_perception.geometry import depth_rays
    cam, ends, hit = depth_rays(np.full((480, 640), cam_h, np.float32), K, pose,
                                DOWN_OFFSET_FRD, stride=40, mount=DOWN_MOUNT)
    assert hit.all() and np.allclose(ends, pts, atol=1e-5)
    assert cam[2] == pytest.approx(cam_h)
    assert ground(cols=slice(560, None))[:, 1].mean() > pts[:, 1].mean() + 2.0    # east
    assert ground(rows=slice(440, None))[:, 0].mean() < pts[:, 0].mean() - 2.0    # south
    uvd = project(pts, K, pose, offset_frd=DOWN_OFFSET_FRD, mount=DOWN_MOUNT)
    v, u = np.mgrid[0:480:40, 0:640:40]
    assert uvd[:, 0] == pytest.approx(u.ravel(), abs=1e-4)
    assert uvd[:, 1] == pytest.approx(v.ravel(), abs=1e-4)


def test_the_gimbal_camera_looks_down_at_its_pitch_whatever_the_body_does():
    from wukong_perception.geometry import gimbal_view, project, RGB_GIMBAL
    # Hovering at 6 m, heading north, gimbal 60 deg down: the image's centre
    # falls on the ground about 6 / tan(60 deg) = 3.5 m ahead.
    # 离地 6 米、朝北、云台向下 60 度：画面中心落在前方约 3.5 米处的地面。
    pose, off, mount = gimbal_view((0.0, 0.0, 6.0, 0.0, 0.05, -0.08), math.radians(-60))
    assert pose[4:] == (0.0, 0.0)
    cam_h = 6.0 - off[2]
    ahead = off[0] + cam_h / math.tan(math.radians(60))
    u, v, d = project(np.array([[ahead, 0.0, 0.0]]), RGB_GIMBAL, pose, off, mount)[0]
    assert (u, v) == (pytest.approx(960, abs=1e-6), pytest.approx(540, abs=1e-6))
    assert d == pytest.approx(cam_h / math.sin(math.radians(60)))
    # The lens hangs below the body and ahead of the pivot. 镜头在机体下方、俯仰轴前方。
    assert off[0] > 0.041 and 0.098 - 0.033 < -off[2] < 0.098


def test_near_straight_down_a_small_tilt_does_not_turn_the_picture():
    """
    At 87 degrees down half a degree of tilt reads as 10 of roll: no turn of the picture.

    A gutter 5 m aside lay 0.8 to 1.9 m from where it was put (tree_corner in Gazebo).
    """
    from wukong_perception.geometry import body_to_ned, gimbal_view, project, RGB_GIMBAL
    down, tilt = math.radians(-87), math.radians(0.5)
    # The camera as held: its right side to the body's right, tilt below level.
    right = np.array([0.0, math.cos(tilt), math.sin(tilt)])
    ahead = np.array([0.0, math.sin(down) * math.tan(tilt), -math.sin(down)])
    ahead[0] = math.sqrt(1.0 - ahead[1] ** 2 - ahead[2] ** 2)
    held = np.column_stack([ahead, right, np.cross(ahead, right)])
    pitch = -math.asin(held[2, 0])                       # as the gimbal reports them
    roll = math.atan2(held[2, 1], held[2, 2])
    assert math.degrees(pitch) == pytest.approx(-87) and 9.0 < math.degrees(roll) < 10.0
    pose, off, mount = gimbal_view((0.0, 0.0, 10.0, 0.0), pitch, roll)
    assert mount == pytest.approx(held, abs=1e-3)
    level = gimbal_view((0.0, 0.0, 10.0, 0.0), pitch, 0.0)
    aside = [[0.5, 5.0, 0.0]]                            # 5 m to the right of the drone
    u, v, _ = project(aside, RGB_GIMBAL, pose, off, mount)[0]
    u0, v0, _ = project(aside, RGB_GIMBAL, *level)[0]
    assert abs(v - v0) < 5 and abs(u - u0) < 20          # px: 140 to a metre there
    # Looking level, a roll is a roll.
    assert gimbal_view((0.0, 0.0, 5.0, 0.0), 0.0, 0.1)[2] == pytest.approx(
        body_to_ned(0.1, 0.0, 0.0))


def test_rgb_intrinsics():
    from wukong_perception.geometry import RGB_X500_DEPTH
    assert RGB_X500_DEPTH.cx == 960 and RGB_X500_DEPTH.cy == 540
    assert RGB_X500_DEPTH.fx == pytest.approx(960 / math.tan(0.602))


def test_a_frame_in_flight_is_kept_every_metre_or_turn():
    from wukong_perception.geometry import new_viewpoint
    last = (0.0, 0.0, 5.0, math.radians(179))
    assert new_viewpoint(None, last)
    assert not new_viewpoint(last, (0.6, 0.6, 5.0, math.radians(179)))     # 0.85 m
    assert new_viewpoint(last, (0.6, 0.6, 5.6, math.radians(179)))         # 1.0 m, climbing
    assert not new_viewpoint(last, (0.0, 0.0, 5.0, math.radians(-170)))    # 11 deg across south
    assert new_viewpoint(last, (0.0, 0.0, 5.0, math.radians(-165)))        # 16 deg


def test_the_depth_range_must_be_a_positive_number_of_metres():
    assert depth_range_from('10') == 10.0
    assert depth_range_from(' 18.5 ') == 18.5
    for bad in ('0', '-1', 'nan', 'inf', 'ten', ''):
        with pytest.raises(ValueError, match='WUKONG_DEPTH_RANGE'):
            depth_range_from(bad)


def test_how_much_of_a_gutters_bottom_shows_over_its_lip():
    # A gutter along north 10, its lip to the south (outward), the lip's top at 3.0 m.
    # 沿北 10 米的水槽，外沿朝南，外沿顶高 3.0 米。
    from wukong_perception.geometry import channel_bottom_share
    g = {'start': (10.0, -1.0), 'end': (10.0, 1.0), 'outward': (-1.0, 0.0), 'lip_top': 3.0}
    level = channel_bottom_share((5.5, 0.0, 3.9), **g)       # 4.5 m out, 0.9 m up
    assert level == 0.0
    above = channel_bottom_share((9.0, 0.0, 6.1), **g)       # 1 m out, 3.1 m up: 72 deg
    # From x = depth * d / (h - depth) in, of a 0.14 m bottom: about 0.73.
    d, h = 1.0 - 0.07, 3.1 + 0.13
    assert above == pytest.approx(1 - 0.13 * d / (h - 0.13) / 0.14, abs=0.06)
    assert channel_bottom_share((10.0, 0.0, 6.0), **g) == 1.0   # straight over it
    assert channel_bottom_share((9.0, 0.0, 2.95), **g) == 0.0   # below the lip's top


def test_the_lens_of_a_photo():
    from wukong_perception.geometry import CAMERA_OFFSET_FRD, photo_lens
    n, e, up = photo_lens((1.0, 2.0, 5.0, 0.0, 0.0, 0.0))
    assert (n, e, up) == pytest.approx((1.0 + CAMERA_OFFSET_FRD[0], 2.0,
                                        5.0 - CAMERA_OFFSET_FRD[2]))
    n, e, up = photo_lens((1.0, 2.0, 5.0, 0.0, 0.0, 0.0, -math.pi / 2, 0.0))
    assert up < 5.0 + 0.1 and n > 1.0                        # below the body, ahead of it
