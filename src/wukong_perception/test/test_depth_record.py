# Copyright 2026 Yue Zhang
# SPDX-License-Identifier: Apache-2.0
"""DepthRecord: frames converted again give the same rays and points, also after saving."""

import numpy as np
import pytest
from wukong_perception import geometry
from wukong_perception.depth_record import DepthRecord, FLIGHT, SCAN
from wukong_perception.geometry import depth_rays, depth_to_points, Intrinsics

K = Intrinsics(432.5, 432.5, 320.0, 240.0)


def _depth(seed=0):
    rng = np.random.default_rng(seed)
    d = rng.uniform(1.0, 12.0, (480, 640)).astype(np.float32)
    d[:100] = np.inf                       # sky: no return
    d[200:210] = 0.0                       # invalid
    return d


def test_frames_saved_and_loaded_convert_to_the_same_rays_and_points(tmp_path):
    rec = DepthRecord()
    pose = (1.0, -2.0, 5.5, 0.3, 0.01, -0.02)
    scan, flight = _depth(0), _depth(1)
    rec.add(SCAN, 'station 1', scan, 4, K, pose, True)
    rec.add(FLIGHT, '', flight, 8, K, pose[:4], False)
    rec.took([0])
    rec.took([1])
    rec.save(str(tmp_path / 'r.npz'))
    back = DepthRecord.load(str(tmp_path / 'r.npz'))
    assert back.taken == [[0], [1]] and back.depth_range == geometry.DEPTH_RANGE
    for f, depth, stride in zip(back.frames, (scan, flight), (4, 8)):
        cam, ends, hit = depth_rays(depth, K, f.pose, stride=stride)
        c2, e2, h2 = f.rays()
        assert c2 == cam and np.array_equal(e2, ends.astype(np.float32))
        assert np.array_equal(h2, hit)
    assert np.array_equal(back.frames[0].points(), depth_to_points(scan, K, pose, stride=4))
    assert back.frames[1].pose == pose[:4] and not back.frames[1].free
    assert back.frames[0].label == 'station 1' and back.frames[1].kind == FLIGHT


def test_a_record_is_converted_again_only_with_its_own_depth_range():
    DepthRecord().check_range()                       # made in this process: fine
    other = geometry.DEPTH_RANGE + 8.5
    with pytest.raises(ValueError, match=f'WUKONG_DEPTH_RANGE={other:g}'):
        DepthRecord(other).check_range()


def test_a_frame_of_the_down_camera_converts_again_as_the_down_camera(tmp_path):
    rec = DepthRecord()
    pose = (1.0, -2.0, 9.0, 0.3, 0.0, 0.0)
    d = _depth(2)
    rec.add(SCAN, 'roof ring station 1 (down)', d, 4, K, pose, True, 'down')
    rec.add(SCAN, 'roof ring station 1', d, 4, K, pose, True)
    path = str(tmp_path / 'rec.npz')
    rec.save(path)
    down, forward = DepthRecord.load(path).frames
    assert (down.camera, forward.camera) == ('down', 'forward')
    offset, mount = geometry.DEPTH_CAMERAS['down']
    want = depth_to_points(d, K, pose, offset, stride=4, mount=mount)
    np.testing.assert_array_equal(down.points(), want)
    assert down.points()[:, 2].max() < pose[2]               # all below the vehicle
    assert not np.array_equal(forward.points(), want)
    with pytest.raises(ValueError):
        rec.add(SCAN, 'x', d, 4, K, pose, True, 'up')


def test_frames_taken_between_decisions_are_noted_with_the_next_ones():
    """The keeper's takes and the decision's are one list to a replay: the map it finds."""
    rec = DepthRecord()
    rec.took([0, 1])
    rec.between = True
    rec.took([2])
    rec.took([3, 4])
    assert rec.taken == [[0, 1]]
    rec.between = False
    rec.took([5])
    rec.took([])
    assert rec.taken == [[0, 1], [2, 3, 4, 5], []]
