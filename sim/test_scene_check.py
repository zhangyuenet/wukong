# Copyright 2026 Yue Zhang
# SPDX-License-Identifier: Apache-2.0
"""
Tests for the check of a scene against its site's prior (sim/scene_check.py).

    python3 -m pytest sim/test_scene_check.py
"""

import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

import numpy as np  # noqa: E402
import prior  # noqa: E402
import pytest  # noqa: E402
import scenario  # noqa: E402
import scene_check  # noqa: E402

PX4_WORLD = os.path.join(os.environ.get('PX4_DIR', os.path.expanduser(
    '~/wip/wukong_deps/PX4-Autopilot')), 'Tools/simulation/gz/worlds/default.sdf')
needs_px4 = pytest.mark.skipif(not os.path.exists(PX4_WORLD), reason='needs PX4 default world')


def _generate(tmp_path_factory, name):
    out = tmp_path_factory.mktemp('scenes')
    assert scenario.main([os.path.join(HERE, 'scenarios', f'{name}.yaml'), '--out', str(out)]) == 0
    return out / name


@pytest.fixture(scope='module')
def scene(tmp_path_factory):
    return _generate(tmp_path_factory, 'close_neighbours')


def _site(scene, tmp_path, **errors):
    """Write a prior of the scene with errors put in, as a site's lidar would differ."""
    import json
    with open(scene / 'truth.json', encoding='utf-8') as f:
        truth = json.load(f)
    origin, res, built, other = prior.make(str(scene / f'wukong_{scene.name}.sdf'), truth, errors)
    path = str(tmp_path / 'prior.npz')
    prior.save(path, origin, res, built, other)
    return path


@needs_px4
def test_what_the_scene_has_and_the_site_does_not_is_not_the_site_s(scene, tmp_path):
    # Drawn where the lidar sees nothing: as a block built on paper only, a tree
    # planted in the scene only. The whole prior is off, as a satellite fix is.
    path = _site(scene, tmp_path, offset=[1.2, -1.6], missing=['house/addition', 'tree_3_spruce'])
    (dn, de, agree), reaches, missing = scene_check.check(str(scene), path, error=2.5)
    assert abs(dn - 1.2) <= 0.25 and abs(de + 1.6) <= 0.25 and agree > 0.9
    bad = {r.name for r in reaches if not r.site_s}
    assert bad == {'house/addition', 'tree_3_spruce'}
    lines = scene_check.report('close_neighbours', (dn, de, agree), reaches, missing)
    assert lines[-1] == "FAIL: not the site's: tree_3_spruce, house/addition"


@needs_px4
def test_a_scene_drawn_to_its_site_passes(scene, tmp_path):
    path = _site(scene, tmp_path, offset=[-0.7, 0.4])
    (dn, de, _), reaches, missing = scene_check.check(str(scene), path, error=2.5)
    assert (dn, de) == (-0.5, 0.5)
    assert all(r.site_s for r in reaches) and not missing
    assert max(r.beyond for r in reaches) == 0.0


@needs_px4
def test_what_the_site_has_and_the_scene_does_not_is_listed_nearest_the_target(scene, tmp_path):
    path = _site(scene, tmp_path)
    z = dict(np.load(path))
    origin = z['origin']
    # A shed 2.5 m high, 3 m by 2 m, 10 m from the house, and a fence 2 m high and
    # 10 m long, 5 m from it, in the front yards: neither drawn.
    for (n0, n1, e0, e1, h) in ((-4.0, -1.0, 10.0, 12.0, 2.5), (2.0, 2.5, -12.0, -2.0, 2.0)):
        r = slice(int((n0 - origin[0]) / prior.RES), int((n1 - origin[0]) / prior.RES))
        c = slice(int((e0 - origin[1]) / prior.RES), int((e1 - origin[1]) / prior.RES))
        z['other'][r, c] = h
    np.savez_compressed(path, **z)
    _, reaches, missing = scene_check.check(str(scene), path, error=0.0)
    assert all(r.site_s for r in reaches)
    assert [(m.layer, m.area, m.height) for m in missing] == [
        ('other', 5.0, 2.0), ('other', 6.0, 2.5)]
    assert missing[0].from_target < missing[1].from_target


@needs_px4
def test_the_house_of_an_m2_scene_is_measured(tmp_path_factory, tmp_path):
    # The M2 scenes keep their house apart from the buildings: it is measured all the
    # same, and a prior without it fails.
    basic = _generate(tmp_path_factory, 'basic')
    _, reaches, _ = scene_check.check(str(basic), _site(basic, tmp_path), error=2.5)
    assert [(r.name, r.kind) for r in reaches] == [('house', 'building')]
    assert reaches[0].area > 50.0 and reaches[0].site_s
    _, reaches, _ = scene_check.check(str(basic), _site(basic, tmp_path, missing=['house']),
                                      error=2.5)
    assert not reaches[0].site_s


def test_a_scene_with_no_building_is_not_checked(monkeypatch, tmp_path):
    crown = np.zeros((8, 8), dtype=bool)
    crown[2:4, 2:4] = True
    monkeypatch.setattr(scene_check, 'scene_objects', lambda d: (
        (0.0, 0.0), prior.RES, [('tree_1', 'deciduous', crown)], np.zeros((8, 8))))
    (tmp_path / 'truth.json').write_text('{}')
    (tmp_path / 'map.yaml').write_text('')
    path = str(tmp_path / 'prior.npz')
    prior.save(path, (0.0, 0.0), prior.RES, np.full((8, 8), np.nan), np.full((8, 8), np.nan))
    with pytest.raises(ValueError, match='no building'):
        scene_check.check(str(tmp_path), path)
    assert scene_check.main([str(tmp_path), '--prior', path]) == 2


def test_the_prior_is_placed_no_further_than_its_error_diagonally():
    # The prior's building is 2.5 m off each way, 3.5 m in all: with 2.5 m of error it may
    # not be placed there, however well it agrees.
    res = prior.RES
    scene = np.zeros((40, 40), dtype=bool)
    scene[10:18, 10:18] = True
    lidar = np.full((40, 40), np.nan)
    lidar[15:23, 15:23] = 6.0
    dn, de, agree = scene_check.place(scene, lidar, (0.0, 0.0), res, (0.0, 0.0), 2.5)
    assert np.hypot(dn, de) <= 2.5 and agree < 1.0
    assert scene_check.place(scene, lidar, (0.0, 0.0), res, (0.0, 0.0), 3.6) == (2.5, 2.5, 1.0)


def test_a_rim_past_the_lidar_is_the_site_s_and_a_piece_is_not():
    rim = scene_check.Reach('house/main', 'building', 140.0, scene_check.PAST_AREA, 1.4)
    piece = scene_check.Reach('house/back', 'building', 30.0, scene_check.PAST_AREA + 0.25, 2.5)
    away = scene_check.Reach('tree_9', 'deciduous', 20.0, 0.0, 0.0, outside=True)
    assert rim.site_s and not piece.site_s and away.site_s
    lines = scene_check.report('s', (0.0, 0.0, 1.0), [piece, rim, away], [])
    assert lines[-1] == "FAIL: not the site's: house/back"
    assert "past the prior's edge: not measured" in lines[-2]


def test_pieces_and_distances_on_a_grid():
    mask = np.zeros((6, 6), dtype=bool)
    mask[0, 0] = mask[1, 1] = True          # one piece, corner to corner
    mask[4, 4] = mask[4, 5] = True
    assert sorted(len(b) for b in scene_check._blobs(mask)) == [2, 2]
    d = scene_check._distances(np.array([[0, 0], [3, 4]]), np.array([[0, 0]]), 0.5)
    assert list(d) == [0.0, 2.5]
    assert scene_check._dilate(mask, 1)[2, 2] and not scene_check._dilate(mask, 1)[3, 0]
