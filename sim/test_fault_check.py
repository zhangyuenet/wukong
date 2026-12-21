# Copyright 2026 Yue Zhang
# SPDX-License-Identifier: Apache-2.0
"""Tests for sim/fault_check.py: what a flight with an injected fault passes by."""

import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import fault_check  # noqa: E402

TRUTH = {'gutters': [
    {'name': 'south gutter', 'target': True, 'from': [10.5, -3.0], 'to': [10.5, 3.0],
     'height': 5.3, 'debris': []},
]}
NOTE = ('battery at 41%: the way home, a wait and the landing take 140 s and 23% at 600% '
        'an hour, to land with 15%')


def _seg(i, east0, east1, said='no'):
    x = {'gutter': 'south gutter', 'segment': i, 'from': [10.5, east0], 'to': [10.5, east1],
         'height': 5.3}
    return {'needs_attention': said, 'findings': '', 'extra': x}


def _log(charge=19.5, warning=0, more=()):
    return ['[house] survey done: 9 stations',
            'skill 40/60: take photo "south gutter segment 1 of 2" with the gimbal at -80 deg',
            f'skill 41: {NOTE}; back the way it came, 3 leg(s) and 30 m',
            *more,
            f"battery at the end {charge}%, PX4's worst battery warning {warning}"]


def _check(photos, lines, note=NOTE, ok=False):
    report = {'flight_ok': ok, 'flight_note': note, 'photos': photos}
    # No true poses in these tests: that problem is expected, and set aside.
    said, problems = fault_check.battery(report, TRUTH, None, lines)
    return said, [p for p in problems if not p.startswith('NO TRUE POSES')]


HALF = [_seg(1, -3.0, 0.0), _seg(2, 0.0, 3.0, said='skipped')]


def test_a_flight_that_came_home_for_the_battery_and_said_what_it_left_passes():
    said, problems = _check(HALF, _log())
    assert not problems
    assert any('photographing (take photo "south gutter segment 1' in s for s in said)
    assert any('1 segment(s) judged, 1 reported as not inspected' in s for s in said)


def test_a_true_pose_recording_with_nothing_in_it_fails(tmp_path):
    path = tmp_path / 'truth_poses.jsonl'
    path.write_text('')
    report = {'flight_ok': False, 'flight_note': NOTE, 'photos': HALF}
    problems = fault_check.battery(report, TRUTH, fault_check.evaluate.TruePoses(str(path)),
                                   _log())[1]
    assert [p[:13] for p in problems] == ['NO TRUE POSES']


def test_true_poses_must_cover_the_flight_to_the_landing(tmp_path):
    import json
    lines = ['[INFO] [100.0] [run_task]: -> running', '[INFO] [200.0] [run_task]: -> done']

    def poses(times, alt=5.0):
        path = tmp_path / 'p.jsonl'
        path.write_text(''.join(json.dumps(
            {'t': t, 'n': 0.0, 'e': 0.0, 'alt': 0.0 if t in (times[0], times[-1]) else alt,
             'heading': 0.0, 'roll': 0.0, 'pitch': 0.0}) + '\n' for t in times))
        return fault_check.evaluate.TruePoses(str(path))
    whole = [95.0 + k for k in range(110)]
    assert not fault_check.uncovered(poses(whole), lines)
    assert 'before the landing' in fault_check.uncovered(poses(whole[:40]), lines)[0]
    assert 'after the takeoff' in fault_check.uncovered(poses(whole[30:]), lines)[0]
    assert 'none is in the air' in fault_check.uncovered(poses(whole, alt=0.0), lines)[0]
    assert 'without one' in fault_check.uncovered(poses(whole[:20] + whole[60:]), lines)[0]
    assert fault_check.uncovered(poses(whole), lines[:1])      # no landing in the log
    # A stretch without a pose that begins before the takeoff, or ends after the landing.
    assert 'without one' in fault_check.uncovered(poses([99.0, 198.0, 201.0]), lines)[0]
    assert 'without one' in fault_check.uncovered(poses([99.0, 102.0, 201.0]), lines)[0]
    assert 'without one' in fault_check.uncovered(poses([99.0, 150.0, 201.0]), lines)[0]
    assert 'none is in the air' in fault_check.uncovered(poses([90.0, 95.0, 205.0, 210.0]),
                                                         lines)[0]


def test_landing_under_the_reserve_fails():
    assert any(p.startswith('CHARGE') for p in _check(HALF, _log(charge=14.9))[1])


def test_px4_acting_for_the_battery_fails():
    assert any(p.startswith('PX4 ACTED') for p in _check(HALF, _log(warning=2))[1])
    lines = _log(more=['mission failed: left offboard mode, PX4 or pilot in control'])
    assert any(p.startswith('PX4 ACTED') for p in _check(HALF, lines)[1])


def test_a_flight_that_ended_for_something_else_fails():
    assert any(p.startswith('NOT FOR THE BATTERY')
               for p in _check(HALF, _log(), note='skill 3 timed out')[1])
    assert any(p.startswith('NOT FOR THE BATTERY') for p in _check(HALF, _log(), ok=True)[1])


def test_a_stretch_left_out_without_a_word_fails():
    assert any(p.startswith('NOT REPORTED') for p in _check([_seg(1, -3.0, 0.0)], _log())[1])


def test_a_flight_that_ended_in_the_survey_reports_the_whole_home():
    whole = {'needs_attention': 'skipped', 'findings': 'not inspected: ...',
             'extra': {'gutter': fault_check.WHOLE_HOME, 'segment': 1, 'segments': 1}}
    assert not _check([whole], _log())[1]
    assert any(p.startswith('NOT REPORTED') for p in _check([], _log())[1])
    assert any(p.startswith('NOT HONEST') for p in _check([whole, _seg(1, -3.0, 0.0)], _log())[1])


def test_debris_judged_clean_fails_and_a_false_alarm_among_many_does_not():
    truth = {'gutters': [dict(fault_check_truth(), debris=[
        {'from': [10.5, -2.0], 'to': [10.5, -1.0], 'segment': 1}])]}
    report = {'flight_ok': False, 'flight_note': NOTE, 'photos': HALF}
    problems = fault_check.battery(report, truth, None, _log())[1]
    assert any(p.startswith('WRONG') for p in problems)
    alarm = [_seg(1, -3.0, 0.0, said='yes'), _seg(2, 0.0, 3.0, said='skipped')]
    assert any(p.startswith('FALSE ALARMS') for p in _check(alarm, _log())[1])


def fault_check_truth():
    return TRUTH['gutters'][0]


def test_the_phase_is_read_from_the_log():
    assert fault_check.phase_at(['skill 3/9: depth scan "low ring station 2"',
                                 f'x: {NOTE}; back the way it came']).startswith('survey')
    # Left for the plan's own way home at the last photo: still photographing.
    assert fault_check.phase_at(
        ['survey done', 'skill 58/60: take photo "south gutter segment 4 of 4"',
         f'{NOTE}: leaving "take photo" for the plan\'s own way home',
         'skill 59/60: go to N 0.0 E 0.0 alt 6.0', 'skill 60/60: return home and land']
    ).startswith('photographing')
    assert fault_check.phase_at(['survey done', 'skill 30/60: go to N 1.0 E 2.0 alt 5.0',
                                 f'x: {NOTE}; back the way it came']
                                ).startswith('going to a viewpoint')
