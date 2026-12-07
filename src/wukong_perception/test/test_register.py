# Copyright 2026 Yue Zhang
# SPDX-License-Identifier: Apache-2.0
"""Lining scans up: each scan's heading error is found, about the vehicle's position."""

import math

import numpy as np
from wukong_perception.register import align_one, align_scans, PlaneModel

# A box house: north 12..22, east -6.5..6.5, walls 5.5 m high, a flat roof.
# 盒子形的房屋：北 12..22、东 -6.5..6.5，墙高 5.5 米，平屋顶。
N0, N1, E0, E1, TOP = 12.0, 22.0, -6.5, 6.5, 5.5


def _surfaces(step=0.1):
    """Return (points, normals) on the house and the ground round it."""
    pts, nrm = [], []

    def grid(a, b, da, db):
        u, v = np.meshgrid(np.arange(0, 1, step / da), np.arange(0, 1, step / db))
        return a[None] + np.outer(u.ravel(), b[0]) + np.outer(v.ravel(), b[1])
    for (p0, du, dv, n) in [
            ((N0, E0, 0), (0, E1 - E0, 0), (0, 0, TOP), (-1, 0, 0)),     # south wall
            ((N1, E0, 0), (0, E1 - E0, 0), (0, 0, TOP), (1, 0, 0)),      # north wall
            ((N0, E0, 0), (N1 - N0, 0, 0), (0, 0, TOP), (0, -1, 0)),     # west wall
            ((N0, E1, 0), (N1 - N0, 0, 0), (0, 0, TOP), (0, 1, 0)),      # east wall
            ((N0, E0, TOP), (N1 - N0, 0, 0), (0, E1 - E0, 0), (0, 0, 1)),  # roof
            ((-8.0, -22.0, 0), (40.0, 0, 0), (0, 44.0, 0), (0, 0, 1))]:  # ground
        du, dv = np.array(du, float), np.array(dv, float)
        p = grid(np.array(p0, float), (du, dv), np.linalg.norm(du), np.linalg.norm(dv))
        on_house = (p[:, 0] > N0) & (p[:, 0] < N1) & (p[:, 1] > E0) & (p[:, 1] < E1)
        if n == (0, 0, 1) and p0[2] == 0:
            p = p[~on_house]                                     # no ground under the house
        pts.append(p)
        nrm.append(np.tile(np.array(n, float), (len(p), 1)))
    return np.vstack(pts), np.vstack(nrm)


def _scan(pts, nrm, at, heading, error_deg, reach=18.0, half_fov_deg=40.0):
    """Return what a level camera at `at` facing `heading` sees, converted with the heading off."""
    rel = pts - np.asarray(at)
    rng = np.linalg.norm(rel, axis=1)
    bearing = np.arctan2(rel[:, 1], rel[:, 0])
    off = np.abs((bearing - heading + math.pi) % (2 * math.pi) - math.pi)
    seen = ((rng < reach) & (off < math.radians(half_fov_deg))
            & (np.einsum('ij,ij->i', nrm, -rel) > 0)
            & (np.abs(rel[:, 2]) < rng * math.tan(math.radians(29))))
    p = pts[seen]
    e = math.radians(error_deg)
    cs, sn = math.cos(e), math.sin(e)
    r = p[:, :2] - np.asarray(at[:2])
    out = p.copy()
    out[:, 0] = at[0] + cs * r[:, 0] - sn * r[:, 1]
    out[:, 1] = at[1] + sn * r[:, 0] + cs * r[:, 1]
    return out


def _ring(errors, alt=7.0, radius=14.0):
    centre = ((N0 + N1) / 2, (E0 + E1) / 2)
    stations, clouds = [], []
    pts, nrm = _surfaces()
    for k, err in enumerate(errors):
        a = 2 * math.pi * k / len(errors)
        at = (centre[0] + radius * math.cos(a), centre[1] + radius * math.sin(a), alt)
        heading = math.atan2(centre[1] - at[1], centre[0] - at[0])
        stations.append(at)
        clouds.append(_scan(pts, nrm, at, heading, err))
    return stations, clouds


def test_each_scans_heading_error_is_found():
    # As in Gazebo: several degrees off right after takeoff, then a degree or two
    # either way. 和 Gazebo 中一样：刚起飞时差好几度，之后正负一两度。
    errors = [-6.0, -1.4, 0.4, 1.5, 0.9, -1.5, -2.3, 0.7]
    stations, clouds = _ring(errors)
    out, al = align_scans(clouds, [s[:2] for s in stations])
    found = np.array(al.headings)
    assert np.max(np.abs(found + np.array(errors))) < 0.6, found
    assert all(abs(s[0]) < 0.15 and abs(s[1]) < 0.15 for s in al.shifts)
    assert min(al.matched) > 0.3
    # The north wall, seen 6 degrees off from the first station, is back in place:
    # before, its ends were half a metre out. 第一站偏了 6 度看到的北墙回到原处
    # （原来两端偏出半米以上）。

    def off(cloud):
        wall = cloud[(np.abs(cloud[:, 0] - N1) < 1.0) & (cloud[:, 2] > 0.5)
                     & (cloud[:, 2] < TOP - 0.3)]
        return np.percentile(np.abs(wall[:, 0] - N1), 95)
    assert off(clouds[0]) > 0.5 and off(out[0]) < 0.1


def test_points_off_the_planes_do_not_turn_a_scan():
    # A camera 9 m in front of the south wall (a 10 m depth range) sees a hedge
    # 0.25-0.3 m in front of the wall's east end, which no other scan saw. Within
    # the gate, its points used to pull as hard as the wall's: the heading came
    # out 0.65-0.8 deg off. The scene is moved off the voxel grid: points exactly
    # on a voxel's face hop between two voxels and the fit swings.
    shift = np.array([0.27, 0.13, 0.31])
    pts, nrm = _surfaces()
    pts = pts + shift
    at = (N0 - 9.0 + shift[0], 3.0 + shift[1], 4.8)
    models = [PlaneModel(pts, res) for res in (1.0, 0.6)]
    for gap, error in ((0.3, -2.0), (0.25, 2.0)):
        u, v = np.meshgrid(np.arange(0.0, 3.0, 0.1), np.arange(0.0, 1.5, 0.1))
        hedge = np.column_stack([np.full(u.size, N0 - gap), E1 - 0.5 - u.ravel(),
                                 0.3 + v.ravel()]) + shift
        seen = np.vstack([pts, hedge])
        normals = np.vstack([nrm, np.tile([-1.0, 0.0, 0.0], (len(hedge), 1))])
        src = _scan(seen, normals, at, 0.0, error, reach=10.0)
        x = np.zeros(4)
        for model in models:
            x, _ = align_one(src, at[:2], model, x)
        assert abs(math.degrees(x[0]) + error) < 0.2, (gap, math.degrees(x[0]))


def test_scans_left_out_or_matching_nothing_stay_as_they_are():
    stations, clouds = _ring([2.0, -1.0, 1.0, 0.0])
    far = np.column_stack([np.full(400, 80.0), np.linspace(70.0, 90.0, 400), np.full(400, 3.0)])
    clouds = clouds + [far, clouds[1].copy()]
    centres = [s[:2] for s in stations] + [(75.0, 80.0), stations[1][:2]]
    out, al = align_scans(clouds, centres, survey=[True] * 5 + [False])
    assert np.array_equal(out[4], far) and al.headings[4] == 0.0     # nothing to match
    assert np.array_equal(out[5], clouds[5]) and al.headings[5] == 0.0   # not taking part


def test_planes_are_found_on_walls_and_roofs_but_not_at_corners():
    pts, nrm = _surfaces(step=0.1)
    m = PlaneModel(pts, 0.6)
    at = m.lookup(np.array([[N0, 0.1, 2.0], [17.1, 0.1, TOP], [N0, E0, 2.0]]))
    assert at[0] >= 0 and abs(m.normals[at[0]][0]) > 0.99     # the south wall faces north-south
    assert at[1] >= 0 and abs(m.normals[at[1]][2]) > 0.99     # the roof is level
    assert at[2] == -1                                         # a corner is no plane


def test_points_in_a_row_are_no_plane():
    # A row along a wall's top edge, as a scan's points can lie: neither of the
    # two smaller spreads tells a normal; only rounding did.
    row = np.column_stack([np.full(12, 12.3), np.linspace(0.05, 0.95, 12), np.full(12, 5.5)])
    m = PlaneModel(row, 1.0)
    assert m.lookup(row[:1])[0] == -1


def test_the_planes_of_all_scans_but_one_are_those_of_the_others_points():
    # Lining each scan up with the others takes the planes of all of them but
    # one, in turn: kept as sums and one taken away, they are the planes made
    # from the other scans' points, also after scans have moved.
    from wukong_perception.register import _sums, _Together, _turn
    stations, clouds = _ring([2.0, -1.0, 1.0, 0.0, 1.5, -2.0])
    res = 0.6
    sums = [_sums(c, res) for c in clouds]
    together = _Together(sums, res)
    for k, x in ((1, [0.03, 0.1, -0.2, 0.05]), (4, [-0.02, 0.0, 0.3, 0.0])):
        moved = _turn(clouds[k], np.asarray(stations[k][:2]), np.array(x))
        new = _sums(moved, res)
        together.move(sums[k], new)
        sums[k], clouds[k] = new, moved
    for k in range(len(clouds)):
        a = together.without(sums[k])
        b = PlaneModel(np.vstack([c for j, c in enumerate(clouds) if j != k]), res)
        assert np.array_equal(a.keys, b.keys)
        assert np.allclose(a.centres, b.centres, atol=1e-9)
        assert np.allclose(np.abs(np.einsum('ij,ij->i', a.normals, b.normals)), 1.0, atol=1e-9)
