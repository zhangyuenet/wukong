# Copyright 2026 Yue Zhang
# SPDX-License-Identifier: Apache-2.0
"""Tests for the route of the class A+D sensor check (sensor_check_node)."""

import math

import pytest
from wukong_flight.skills import GoTo, Scan, TakePhoto
from wukong_mission.sensor_check_node import ABOVE, LIP, OUT, plan_for

# Two gutters, 10 m north and 20 m north of the takeoff point, facing south and
# north; debris below the lip on both, longer on the far one.
# 两条水槽，分别在起飞点以北 10 米（朝南）和 20 米（朝北），都有低于外沿的杂物，远的更长。
TRUTH = {'gutters': [
    {'name': 'south gutter', 'side_bearing_deg': 180.0, 'height': 2.7,
     'from': [10.0, -5.0], 'to': [10.0, 5.0],
     'debris': [{'from': [10.0, 1.0], 'to': [10.0, 1.4], 'segment': 2, 'top': 0.03}]},
    {'name': 'north gutter', 'side_bearing_deg': 0.0, 'height': 2.7,
     'from': [20.0, -5.0], 'to': [20.0, 5.0],
     'debris': [{'from': [20.0, -2.0], 'to': [20.0, 0.0], 'segment': 1, 'top': 0.05},
                {'from': [20.0, 3.0], 'to': [20.0, 4.0], 'segment': 2, 'top': 0.3}]},
]}


def test_the_check_looks_at_debris_below_the_lip_on_the_side_facing_the_takeoff_point():
    skills, aim = plan_for(TRUTH)
    assert aim['gutter'] == 'south gutter'
    vn, ve, alt = aim['view']
    assert (vn, ve) == pytest.approx((10.0 - OUT, 1.2))          # 1 m south of it
    assert alt == pytest.approx(2.7 + LIP + ABOVE)
    assert aim['gimbal_pitch_deg'] == -round(math.degrees(math.atan2(ABOVE, OUT)))


def test_it_comes_straight_down_to_the_viewpoint_and_climbs_back_the_same_way():
    skills, aim = plan_for(TRUTH)
    gotos = [s for s in skills if isinstance(s, GoTo)]
    high = 2.7 + 6.0
    assert [(g.north, g.east) for g in gotos] == [tuple(aim['view'][:2])] * 3
    assert [g.altitude for g in gotos] == pytest.approx([high, aim['view'][2], high])
    assert any(isinstance(s, Scan) for s in skills)
    photo = [s for s in skills if isinstance(s, TakePhoto) and s.gimbal_pitch is not None]
    assert photo and photo[0].gimbal_pitch == aim['gimbal_pitch_deg']


def test_a_scene_without_debris_below_the_lip_is_refused():
    above = {'gutters': [dict(TRUTH['gutters'][1], debris=[TRUTH['gutters'][1]['debris'][1]])]}
    with pytest.raises(ValueError, match='below the lip'):
        plan_for(above)
