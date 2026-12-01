# Copyright 2026 Yue Zhang
# SPDX-License-Identifier: Apache-2.0
"""Recording a flight's decisions and giving their inputs again (replay)."""

import json

import numpy as np
import pytest
from wukong_mission.classify import Classification
from wukong_mission.explore import ExploreConfig
from wukong_mission.gutter_task import GutterRequest
from wukong_mission.house_task import HouseTask, OVERVIEW, SurveyConfig
from wukong_mission.judge import FakeJudge
from wukong_mission.replay import (_config, DECISIONS, DEPTH, Recorder, ReplayClassifier,
                                   ReplayDepth)
from wukong_perception.depth_record import DepthRecord, FLIGHT, SCAN
from wukong_perception.geometry import Intrinsics

K = Intrinsics(40.0, 40.0, 32.0, 24.0)
POSE = (0.0, 0.0, 5.0, 0.0)


def _record(frames=3, taken=((0,), (1,), (2,))):
    rec = DepthRecord()
    for i in range(frames):
        rec.add(SCAN if i == 0 else FLIGHT, 'station 1' if i == 0 else '',
                np.full((48, 64), 5.0 + i, np.float32), 4 if i == 0 else 8, K, POSE, True)
    for t in taken:
        rec.took(t)
    return rec


def test_frames_taken_between_decisions_come_with_the_next_decision_s_first_take():
    # Recorded: take 0 between decisions (offline only), takes 1 and 2 in the
    # decision. 记录：第 0 次取帧在两次决策之间（只在离线时），第 1、2 次在决策中。
    rec = _record()
    depth = ReplayDepth(rec)
    depth.begin(1, 1, 1, 3)
    assert depth.clouds and depth.labels == ['station 1'] and len(depth.rays) == 1
    first, second, third = depth.take_frames(), depth.take_frames(), depth.take_frames()
    assert [len(first), len(second), len(third)] == [2, 1, 0]
    for got, n in zip(first + second, (0, 1, 2)):
        assert np.array_equal(got[1], rec.frames[n].rays()[1]) and got[3]
    assert depth.calls == 3                  # one more than in the flight: not the same


def test_takes_a_decision_left_over_come_with_the_next_one():
    depth = ReplayDepth(_record())
    depth.begin(1, 1, 0, 2)
    assert len(depth.take_frames()) == 1      # one call where the flight made two
    depth.begin(1, 1, 2, 3)
    assert len(depth.take_frames()) == 2      # the one left over, and this decision's


def test_house_answers_are_given_again_in_order_and_failures_too():
    unit = [[11.0, -3.0], [11.0, 3.0]]
    events = [{'decide': 'discovery'},
              {'house': {'kind': 'townhouse_row', 'storeys': 2, 'garage': 'none',
                         'unit': unit, 'end_unit': False, 'confidence': 'high',
                         'notes': 'as recorded', 'source': 'model'}},
              {'house_error': 'RuntimeError: network down'}]
    c = ReplayClassifier(events)
    first = c.classify_house('photo', POSE, ((0, 0), (1, 1)), 2.0, '/tmp')
    assert first == Classification('townhouse_row', 2, 'none', ((11.0, -3.0), (11.0, 3.0)),
                                   False, 'high', 'as recorded', 'model')
    with pytest.raises(RuntimeError, match='network down'):
        c.classify_house('photo', POSE, ((0, 0), (1, 1)), 2.0, '/tmp')


def test_settings_the_code_no_longer_has_are_left_out_and_named():
    unknown = []
    s = _config(SurveyConfig, {'low_offset': 6.0, 'end_strip': [0.5, 2.0], 'gone': 1}, unknown)
    assert s.low_offset == 6.0 and s.end_strip == (0.5, 2.0)
    assert unknown == ['SurveyConfig.gone']


class _Depth:
    """A depth source that records, with nothing seen."""

    def __init__(self):
        self.clouds, self.rays, self.record = [], [], DepthRecord()

    def take_frames(self):
        self.record.took([])
        return []


def test_the_recorder_keeps_each_decision_s_inputs_and_note(tmp_path):
    world = tmp_path / 'map.yaml'
    world.write_text('name: test\nmax_building_height: 12.0\n'
                     'limits: {max_altitude: 18.0, max_distance: 45.0}\n')
    from wukong_mission.world import load_world
    t = HouseTask(load_world(str(world)), GutterRequest('x', 'nearest', []), (0.0, 0.0),
                  str(tmp_path), FakeJudge(), 'check the gutters', log=lambda m: None)
    t.explore = ExploreConfig(lead_in=2.0)
    t.depth = _Depth()
    rec = Recorder(t, str(world))
    t.on_photo(OVERVIEW, '/somewhere/photo_01_house_overview.jpg', (*POSE, 0.0, 0.0))
    skills, _, note = t.on_decide('discovery', POSE)
    assert skills is None and note == 'no depth scans'
    assert 'decision(s)' in rec.save(str(tmp_path))
    saved = json.loads((tmp_path / DECISIONS).read_text())
    photo, decide = saved['events']
    assert photo == {'photo': OVERVIEW, 'path': 'photo_01_house_overview.jpg',
                     'pose': [*POSE, 0.0, 0.0]}
    assert decide['decide'] == 'discovery' and decide['note'] == 'no depth scans'
    assert decide['scans'] == 0 and decide['takes_before'] == 0
    assert saved['explore']['lead_in'] == 2.0 and saved['request']['house'] == 'nearest'
    assert saved['world_yaml'] == world.read_text() and (tmp_path / DEPTH).exists()
