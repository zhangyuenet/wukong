# Copyright 2026 Yue Zhang
# SPDX-License-Identifier: Apache-2.0
"""
Tests for the site prior made from a scene, with errors (sim/prior.py).

    python3 -m pytest sim/test_prior.py
"""

import json
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import numpy as np  # noqa: E402
import prior  # noqa: E402
import pytest  # noqa: E402
import scenario  # noqa: E402
import yaml  # noqa: E402

PX4_WORLD = os.path.join(os.environ.get('PX4_DIR', os.path.expanduser(
    '~/wip/wukong_deps/PX4-Autopilot')), 'Tools/simulation/gz/worlds/default.sdf')
needs_px4 = pytest.mark.skipif(not os.path.exists(PX4_WORLD), reason='needs PX4 default world')


def _generate(name, out):
    assert scenario.main([os.path.join(HERE, 'scenarios', f'{name}.yaml'), '--out', str(out)]) == 0
    gen = out / name
    with open(gen / 'truth.json', encoding='utf-8') as f:
        truth = json.load(f)
    with open(gen / 'map.yaml', encoding='utf-8') as f:
        rough = yaml.safe_load(f)
    return gen, truth, rough


def _at(origin, grid, n, e):
    return grid[int((n - origin[0]) / prior.RES), int((e - origin[1]) / prior.RES)]


@needs_px4
def test_the_prior_holds_the_scene_s_heights_and_the_errors_put_in(tmp_path):
    gen, truth, rough = _generate('close_neighbours_prior', tmp_path)
    spec = rough['prior']
    assert spec['heights'] == prior.FILE and spec['position_error'] == 2.5
    assert truth['prior']['offset'] == [1.2, -1.6]           # the drone is not told
    sdf = str(gen / 'wukong_close_neighbours_prior.sdf')
    origin, res, built, other = prior.make(sdf, truth, {})
    # The ridge, north-south over the house's middle; the eaves 4.6 m either side.
    assert _at(origin, built, 15.0, 0.0) == pytest.approx(8.96, abs=0.3)
    assert _at(origin, built, 15.0, 4.2) == pytest.approx(5.4, abs=0.4)
    assert np.isnan(_at(origin, built, 15.0, 5.5))           # the gap to the neighbour
    assert _at(origin, built, 23.0, 0.0) == pytest.approx(3.4, abs=0.4)   # the addition
    # A spruce of the woods: a cone, its top over its trunk.
    assert _at(origin, other, 32.5, 4.5) == pytest.approx(20.0, abs=0.5)
    assert _at(origin, other, 32.5, 6.5) < 12.0
    # Off, out of date and missing the addition and a spruce, as the scenario says.
    o2, _, b2, x2 = prior.make(sdf, truth, truth['prior'])
    assert np.subtract(o2, origin) == pytest.approx((1.2, -1.6))
    assert np.isnan(_at(o2, b2, 24.0 + 1.2, 0.0 - 1.6))      # the addition, built since
    assert _at(o2, b2, 15.0 + 1.2, 0.0 - 1.6) == pytest.approx(8.96, abs=0.3)
    assert np.isnan(_at(o2, x2, 32.5 + 1.2, 4.5 - 1.6))       # the spruce, planted since
    assert _at(o2, x2, 32.5 + 1.2, -9.0 - 1.6) == pytest.approx(19.0 - 2.0, abs=0.5)
    # The grid's lines fall past round metres: edges are not on them.
    assert (np.subtract(origin, prior.PHASE) / prior.RES) == pytest.approx(
        np.round(np.subtract(origin, prior.PHASE) / prior.RES))


@needs_px4
def test_snow_is_only_the_weather_and_a_name_not_in_the_scene_is_refused(tmp_path):
    gen, truth, rough = _generate('basic_snow', tmp_path)
    assert rough['prior']['weather']['snow'] is True and truth['prior'] == {'snow': True}
    with pytest.raises(ValueError):
        prior.make(str(gen / 'wukong_basic_snow.sdf'), truth, {'missing': ['shed']})


@needs_px4
def test_a_car_parked_when_the_data_was_taken_is_in_the_prior_only(tmp_path):
    gen, truth, rough = _generate('driveway', tmp_path)
    assert rough['takeoff'] == {'open_column_radius': 2.5}
    sdf = str(gen / 'wukong_driveway.sdf')
    origin, _, _, other = prior.make(sdf, truth, {})
    assert np.isnan(_at(origin, other, 0.4, 0.1))                       # not in the scene
    o2, _, _, x2 = prior.make(sdf, truth, {'parked': [[0.4, 0.1, 0]]})
    assert _at(o2, x2, 0.4, 0.1) == pytest.approx(prior.CAR[2])
    assert _at(o2, x2, 0.4 + 2.2, 0.1) == pytest.approx(prior.CAR[2])  # nose to the garage
    assert np.isnan(_at(o2, x2, 0.4, 0.1 + 1.3))                        # 1.9 m wide
