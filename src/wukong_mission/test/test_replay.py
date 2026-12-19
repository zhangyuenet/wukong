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
                                   ReplayDepth, ReplayError)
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
    from wukong_mission.replay import _RecordingClassifier
    answer = Classification('townhouse_row', 2, 'none', ((11.0, -3.0), (11.0, 3.0)), False,
                            'high', 'as recorded', 'model')

    class _Live:
        """Answers once, then fails as a network would."""

        def __init__(self):
            self.calls = 0

        def classify_house(self, *args):
            self.calls += 1
            if self.calls > 1:
                raise ConnectionError('network down')
            return answer
    events = []
    live = _RecordingClassifier(_Live(), events)
    assert live.classify_house([('photo', POSE)], 0, ((0, 0), (1, 1)), 2.0, '/tmp') == answer
    with pytest.raises(ConnectionError) as recorded:
        live.classify_house([('photo', POSE)], 0, ((0, 0), (1, 1)), 2.0, '/tmp')
    events = json.loads(json.dumps(events))          # as saved and loaded
    c = ReplayClassifier(events)
    assert c.classify_house([('photo', POSE)], 0, ((0, 0), (1, 1)), 2.0, '/tmp') == answer
    with pytest.raises(RuntimeError) as replayed:
        c.classify_house([('photo', POSE)], 0, ((0, 0), (1, 1)), 2.0, '/tmp')
    # The task words a failure with str(e): it must read the same. Codex's
    # review of PR #1: it read "RuntimeError: network down" in the replay.
    # 任务用 str(e) 描述失败，重放时必须相同；Codex 审查时发现重放成了带类型名的写法。
    assert str(replayed.value) == str(recorded.value) == 'network down'
    assert events[1]['error_type'] == 'ConnectionError'


def test_look_answers_are_given_again_in_order_and_failures_too():
    from wukong_mission.classify import WhatIsIt
    from wukong_mission.replay import _RecordingClassifier
    answer = WhatIsIt(kind='building', confidence='high', notes='a wall under an eave')

    class _Live:
        def __init__(self):
            self.calls = 0

        def classify_house(self, *args):
            raise AssertionError('not asked')

        def what_is_it(self, *args):
            self.calls += 1
            if self.calls > 1:
                raise ConnectionError('network down')
            return answer
    events = []
    live = _RecordingClassifier(_Live(), events)
    assert live.what_is_it(('photo', POSE), [[1.0, 2.0, 3.0]], '/tmp/x.jpg') == answer
    with pytest.raises(ConnectionError):
        live.what_is_it(('photo', POSE), [[1.0, 2.0, 3.0]], '/tmp/x.jpg')
    events = json.loads(json.dumps(events))          # as saved and loaded
    c = ReplayClassifier(events)
    assert c.what_is_it(('photo', POSE), [[1.0, 2.0, 3.0]], '/tmp/x.jpg') == answer
    with pytest.raises(RuntimeError, match='network down'):
        c.what_is_it(('photo', POSE), [[1.0, 2.0, 3.0]], '/tmp/x.jpg')
    with pytest.raises(ReplayError):
        c.what_is_it(('photo', POSE), [[1.0, 2.0, 3.0]], '/tmp/x.jpg')
    # A classifier that cannot look is recorded as one that cannot.
    assert not hasattr(_RecordingClassifier(object(), []), 'what_is_it')


def test_outline_answers_are_given_again_in_order_and_failures_too():
    """What the model marked from above is recorded and replayed as the flight had it."""
    from wukong_mission.replay import _RecordingClassifier

    class _Live:
        def __init__(self):
            self.n = 0

        def mark_target(self, photo, out, ground, hfov_deg, site=None):
            self.n += 1
            if self.n == 2:
                raise RuntimeError('timed out')
            return {'target': [{'x': 1.0, 'y': 2.0}], 'kind': 'detached'}

    events = []
    live = _RecordingClassifier(_Live(), events)
    assert live.mark_target(('a.jpg', ()), 'out.jpg', 0.0, 69.0)['kind'] == 'detached'
    with pytest.raises(RuntimeError):
        live.mark_target(('a.jpg', ()), 'out.jpg', 0.0, 69.0)
    c = ReplayClassifier(events)
    assert c.mark_target(('b.jpg', ()), 'x.jpg', 0.0, 69.0)['target'] == [{'x': 1.0, 'y': 2.0}]
    with pytest.raises(RuntimeError, match='timed out'):
        c.mark_target(('b.jpg', ()), 'x.jpg', 0.0, 69.0)
    with pytest.raises(ReplayError):
        c.mark_target(('b.jpg', ()), 'x.jpg', 0.0, 69.0)
    # A flight that marked nothing is replayed without a photo from above.
    assert not hasattr(_RecordingClassifier(object(), []), 'mark_target')
    assert not hasattr(ReplayClassifier([]), 'mark_target')
    # One that could mark and never came to (the way up not seen free, no photo) is
    # replayed as able to: the task then goes up for the photo as the flight did.
    assert hasattr(ReplayClassifier([], marks=True), 'mark_target')
    assert not hasattr(ReplayClassifier(events, marks=False), 'mark_target')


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


def _task(tmp_path, classifier=None):
    """Return a task over a plain map, with a recording depth source that sees nothing."""
    world = tmp_path / 'map.yaml'
    world.write_text('name: test\nmax_building_height: 12.0\n'
                     'limits: {max_altitude: 18.0, max_distance: 45.0}\n')
    from wukong_mission.world import load_world
    t = HouseTask(load_world(str(world)), GutterRequest('x', 'nearest', []), (0.0, 0.0),
                  str(tmp_path), FakeJudge(), 'check the gutters', log=lambda m: None)
    t.explore = ExploreConfig(lead_in=2.0)
    t.depth = _Depth()
    t.classifier = classifier
    return t, str(world)


def test_the_recorder_keeps_each_decision_s_inputs_and_note(tmp_path):
    t, world = _task(tmp_path)
    rec = Recorder(t, world)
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
    assert decide['gimbal'] is False
    assert saved['explore']['lead_in'] == 2.0 and saved['request']['house'] == 'nearest'
    assert saved['world_yaml'] == open(world).read() and (tmp_path / DEPTH).exists()


def test_a_flight_without_a_classifier_is_replayed_without_one(tmp_path):
    # Codex's review of PR #1: replay always gave the task a classifier, and a
    # task without one refuses at discovery. 回放总是给任务装上分类器，而没有分类器
    # 的任务在发现阶段就拒绝检查。
    from wukong_mission.replay import replay
    t, world = _task(tmp_path)
    rec = Recorder(t, world)
    t.on_decide('discovery', POSE)
    rec.save(str(tmp_path))
    again = replay(str(tmp_path), str(tmp_path))
    assert again.task.classifier is None and [s.same for s in again.steps] == [True]


def test_a_decision_that_raised_is_recorded_whole_and_replayed(tmp_path, monkeypatch):
    # Codex's review of PR #1: the event of a decision that raised had no
    # 'takes', and the replay stopped there with a KeyError. MissionNode notes
    # the error and flies on. 决策抛出异常时事件缺少 takes，回放在那里因 KeyError 停下；
    # 而 MissionNode 记下错误后继续飞。
    from wukong_mission.replay import replay

    def broken(self, pose):
        self._update_voxels()                  # took frames before it failed
        raise RuntimeError('boom')
    monkeypatch.setattr(HouseTask, '_after_discovery', broken)
    t, world = _task(tmp_path)
    rec = Recorder(t, world)
    with pytest.raises(RuntimeError, match='boom'):
        t.on_decide('discovery', POSE)
    t.on_decide('continue', POSE)              # the mission flies on
    rec.save(str(tmp_path))
    first, second = json.loads((tmp_path / DECISIONS).read_text())['events']
    assert first['note'] == 'error: boom' and first['takes'] == 1 and first['skills'] == 0
    again = replay(str(tmp_path), str(tmp_path))
    assert [(s.recorded, s.replayed, s.same) for s in again.steps] == [
        ('error: boom', 'error: boom', True),
        (second['note'], second['note'], True)]
