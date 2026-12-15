# Copyright 2026 Yue Zhang
# SPDX-License-Identifier: Apache-2.0
"""
Tests for the depth camera of the offline checks (sim/raycast.py).

    python3 -m pytest sim/test_raycast.py
"""

import math
import os
import sys

import numpy as np
import pytest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import raycast  # noqa: E402

# A camera looking straight down: its optical axis is the body's down.
DOWN = np.array([[0.0, 0.0, -1.0], [0.0, 1.0, 0.0], [1.0, 0.0, 0.0]])


def _scene(seed=0):
    """Boxes all around, some close, some beyond the camera's range, as triangles and as boxes."""
    rng = np.random.default_rng(seed)
    rows = [[*rng.uniform(-40, 40, 2), rng.uniform(0, 8), *rng.uniform(-0.5, 0.5, 3),
             *rng.uniform(0.2, 6, 3)] for _ in range(120)]
    walls = raycast.boxes_from(rows[:60])
    return raycast.box_triangles(walls), raycast.boxes_from(rows[60:])


@pytest.mark.parametrize('pose, mount, stride', [
    ((0.0, 0.0, 5.0, 0.3), None, 4),
    ((-6.0, 8.0, 2.0, 2.5, 0.1, -0.2), None, 8),
    ((3.0, -2.0, 9.0, -1.2), DOWN, 4),
])
def test_what_no_ray_reaches_is_left_out_and_no_pixel_changes(monkeypatch, pose, mount, stride):
    tris, boxes = _scene()
    kept, real = [], raycast.in_view
    monkeypatch.setattr(raycast, 'in_view', lambda *a: kept.append(real(*a)) or kept[-1])
    culled = raycast.render_depth(tris, pose, stride=stride, boxes=boxes, mount=mount)
    assert [k.mean() < 0.6 for k in kept] == [True, True]      # triangles, then boxes
    monkeypatch.setattr(raycast, 'in_view', lambda centres, *_: np.ones(len(centres), bool))
    every = raycast.render_depth(tris, pose, stride=stride, boxes=boxes, mount=mount)
    assert np.isfinite(every).sum() > 1000
    assert np.array_equal(culled, every)


def test_a_sphere_some_ray_hits_in_range_is_kept_and_most_others_are_not():
    rng = np.random.default_rng(1)
    o = np.array([1.0, -2.0, 4.0])
    f = 320 / math.tan(raycast.DEPTH_HFOV / 2)
    v, u = np.mgrid[0:480:16, 0:640:16]
    cam = np.stack([np.ones_like(u, float), (u - 320) / f, (v - 240) / f], -1).reshape(-1, 3)
    d = cam @ raycast._rot(0.2, -0.3, 1.0).T          # not unit length: depth 1 per unit
    centres = o + rng.uniform(-30, 30, (3000, 3))
    radii = rng.uniform(0.05, 3.0, 3000)
    far = 12.0
    # Where each ray first meets each sphere, in units of its depth.
    w = centres[None] - o
    a = (d * d).sum(1)[:, None]
    b = np.einsum('rk,rsk->rs', d, w)
    disc = b * b - a * ((w * w).sum(2) - radii[None] ** 2)
    with np.errstate(invalid='ignore'):
        t_in = (b - np.sqrt(disc)) / a
        t_out = (b + np.sqrt(disc)) / a
    hit = ((disc >= 0) & (t_out > 0) & (t_in <= far)).any(axis=0)
    kept = raycast.in_view(centres, radii, o, d, far)
    assert hit.sum() > 20
    assert not (hit & ~kept).any()
    assert kept.sum() < 2 * hit.sum()
