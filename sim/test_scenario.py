# Copyright 2026 Yue Zhang
# SPDX-License-Identifier: Apache-2.0
"""
Tests for the scene generators' debris (sim/scenario.py, sim/buildings.py).

    python3 -m pytest sim/test_scenario.py
"""

import json
import math
import os
import random
import re
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import buildings  # noqa: E402
import pytest  # noqa: E402
import scenario  # noqa: E402

PX4_WORLD = os.path.join(os.environ.get('PX4_DIR', os.path.expanduser(
    '~/wip/wukong_deps/PX4-Autopilot')), 'Tools/simulation/gz/worlds/default.sdf')


def _generate(name, out):
    assert scenario.main([os.path.join(HERE, 'scenarios', f'{name}.yaml'), '--out', str(out)]) == 0
    with open(out / name / 'truth.json', encoding='utf-8') as f:
        truth = json.load(f)
    with open(out / name / f'wukong_{name}.sdf', encoding='utf-8') as f:
        return truth, f.read()


def test_a_variant_takes_its_bases_settings():
    cfg = scenario.load(os.path.join(HERE, 'scenarios', 'two_storey_below_lip.yaml'))
    base = scenario.load(os.path.join(HERE, 'scenarios', 'two_storey.yaml'))
    assert cfg['debris'] == 'below_lip' and 'base' not in cfg
    assert {k: v for k, v in cfg.items() if k != 'debris'} == base


def test_a_wrong_debris_kind_or_a_base_with_a_base_is_refused(tmp_path):
    (tmp_path / 'a.yaml').write_text('debris: on_the_roof\n')
    with pytest.raises(ValueError, match='unknown debris'):
        scenario.load(str(tmp_path / 'a.yaml'))
    (tmp_path / 'b.yaml').write_text('base: a\n')
    (tmp_path / 'c.yaml').write_text('base: b\n')
    with pytest.raises(ValueError, match='has a base itself'):
        scenario.load(str(tmp_path / 'c.yaml'))


def test_lying_debris_keeps_place_and_length_and_stays_below_the_lip():
    parts = [(0.5, 0.4, 0.18, (0.4, 0.3, 0.1), 0.2), (1.5, 0.3, 0.26, (0.3, 0.45, 0.15), -0.3)]
    flat = buildings.lie_below_lip(parts, 'leaves')
    assert [(x, ln) for x, ln, *_ in flat] == [(0.5, 0.4), (1.5, 0.3)]
    assert [round(t, 3) for _, _, t, _, _ in flat] == [0.02, 0.05]
    assert all(yw == 0.0 for *_, yw in flat)
    blocked = buildings.lie_below_lip([(0.5, 0.8, 0.36, (0.4, 0.3, 0.1), 0.1)], 'blocked')
    assert round(blocked[0][2], 3) == 0.09 <= buildings.LIP - 0.04


@pytest.mark.skipif(not os.path.isfile(PX4_WORLD), reason='PX4 default world not installed')
@pytest.mark.parametrize('name', ['basic', 'two_storey'])
def test_below_the_lip_moves_only_the_debris(tmp_path, name):
    # The same scene, the same pieces in the same places; only their tops drop
    # below the lip. 同一场景、同样位置的杂物，只是顶面降到外沿以下。
    above, world_above = _generate(name, tmp_path)
    below, world_below = _generate(f'{name}_below_lip', tmp_path)
    assert above['debris'] == 'above_lip' and below['debris'] == 'below_lip'
    n = 0
    for ga, gb in zip(above['gutters'], below['gutters']):
        assert ga['segments'] == gb['segments']
        assert [(d['from'], d['to']) for d in ga['debris']] == \
            [(d['from'], d['to']) for d in gb['debris']]
        assert all(d['top'] > buildings.LIP for d in ga['debris'])
        assert all(d['top'] <= buildings.LIP - 0.04 for d in gb['debris'])
        n += len(gb['debris'])
    assert n > 0

    # Everything in the world but its name and the debris is the same.
    # 世界中除名称和杂物外完全相同。
    def rest(world, scene):
        world = re.sub(r'/[^"<]*/meshes/', '/meshes/', world.replace(f'"wukong_{scene}"', ''))
        return [ln for ln in world.splitlines() if 'debris' not in ln]
    assert rest(world_above, name) == rest(world_below, f'{name}_below_lip')


def test_an_eave_with_a_taller_part_across_its_middle_has_a_gutter_at_each_end(tmp_path):
    # The owner's scene (2026-12-11): a cross gable across two wings left each wing's
    # inner eave out past it at both ends; only the longer end had a gutter.
    cfg = {'name': 'h', 'center': [20.0, 0.0], 'bearing': 90.0, 'blocks': [
        {'name': 'wing', 'size': [12.0, 5.0], 'wall_height': 3.0, 'roof': 'gable',
         'details': False, 'gutters': {'left': 'leaves'}},
        {'name': 'cross', 'offset': [2.0, 0.0], 'size': [3.0, 9.0], 'wall_height': 4.0,
         'roof': 'gable', 'details': False}]}
    _, gutters, _ = buildings.build_house(cfg, 0, random.Random(1), str(tmp_path), True)
    names = [g['name'] for g in gutters]
    assert len(names) == len(set(names))
    wing = {g['name']: g for g in gutters if g['name'].startswith('wing')}
    assert sorted(wing) == ['wing north gutter', 'wing north gutter 2',
                            'wing south gutter', 'wing south gutter 2']
    length = {k: math.dist(g['from'], g['to']) for k, g in wing.items()}
    assert length['wing north gutter'] == pytest.approx(7.0, abs=0.1)     # with the overhang
    assert length['wing north gutter 2'] == pytest.approx(3.0, abs=0.1)
    # The other end takes the side's state, one segment for every 3 m or so.
    assert [s['state'] for s in wing['wing north gutter 2']['segments']] == ['leaves']
    assert [s['state'] for s in wing['wing south gutter 2']['segments']] == ['clean']


@pytest.mark.skipif(not os.path.isfile(PX4_WORLD), reason='PX4 default world not installed')
def test_a_world_draws_its_shadows_finely_and_gives_the_depth_cameras_nothing_new(tmp_path):
    # Every generated world, and the base world, loads the system that sets Ogre 1's
    # shadow texture size: at its default 1024 the lip's shadow on a clean gutter's
    # bottom came out with steps and specks the model judged silt (2026-12-15).
    import xml.etree.ElementTree as ET
    import raycast
    _, world = _generate('basic', tmp_path)
    base = open(os.path.join(HERE, 'worlds', 'wukong_house.sdf'), encoding='utf-8').read()
    for text in (world, base):
        root = ET.fromstring(text)
        plugins = [p for p in root.iter('plugin') if p.get('name') == 'wukong::ShadowTextureSize']
        assert len(plugins) == 1
        size = int(plugins[0].findtext('size'))
        assert size == scenario.SHADOW_TEXTURE_SIZE and size & (size - 1) == 0
        assert size <= 2048          # 4096 slowed the simulation
    # The settings model has no shape: the scene's triangles and boxes are as before.
    path = tmp_path / 'world.sdf'
    path.write_text(world)
    plain = tmp_path / 'plain.sdf'
    plain.write_text(world.replace(scenario.SHADOW_SETTINGS, ''))
    assert scenario.SHADOW_SETTINGS in world
    assert (raycast.load_triangles(str(path)) == raycast.load_triangles(str(plain))).all()
    assert (raycast.load_boxes(str(path))[0] == raycast.load_boxes(str(plain))[0]).all()
