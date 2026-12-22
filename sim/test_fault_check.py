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


# -- a charge that falls at once: the flight may end short of home ------------------------

SHORT = ('battery at 49%: the way home takes 157 s and 63% at 24.2% a minute, to land with '
         'under 10%: down short of it, 3 leg(s) and 16 m on its way, at N 1.8 E 5.4, a place '
         'it may come straight down at')


def _poses(tmp_path, end, alt=0.0):
    """Return true poses of a flight up from (0, 0), across at 6 m, and down at end to alt."""
    import json
    rows = [(100.0, 0.0, 0.0, 0.0), (104.0, 0.0, 0.0, 6.0)]
    rows += [(104.0 + 2 * k, end[0] * k / 23, end[1] * k / 23, 6.0) for k in range(1, 24)]
    rows += [(160.0, end[0], end[1], alt + 2.0), (165.0, end[0], end[1], alt)]
    path = tmp_path / 'p.jsonl'
    path.write_text(''.join(json.dumps({'t': t, 'n': n, 'e': e, 'alt': a, 'heading': 0.0,
                                        'roll': 0.0, 'pitch': 0.0}) + '\n'
                            for t, n, e, a in rows))
    return fault_check.evaluate.TruePoses(str(path))


def _drop(tmp_path, end, alt=0.0, note=SHORT, charge=23.1, warning=0):
    report = {'flight_ok': False, 'flight_note': note,
              'photos': [_seg(1, -3.0, 0.0, said='skipped'), _seg(2, 0.0, 3.0, said='skipped')]}
    lines = ['[INFO] [100.0] [run_task]: -> running', '[house] survey done: 9 stations',
             f'[INFO] [149.0] [run_task]: -> running ({note})',
             '[INFO] [165.0] [run_task]: -> done',
             f"battery at the end {charge}%, PX4's worst battery warning {warning}"]
    return fault_check.battery(report, TRUTH, _poses(tmp_path, end, alt), lines, drop=True,
                               scene='basic')


def test_a_flight_that_came_down_short_of_home_where_it_said_passes(tmp_path):
    """The house of basic stands from N 10 on: N 1.8 E 5.4 is open lawn."""
    said, problems = _drop(tmp_path, (1.5, 5.5))
    assert not problems, problems
    assert any('came down short of home at N 1.5 E 5.5' in s for s in said)
    # With its charge nearly gone, and PX4's warning critical: what a drop is.
    assert not _drop(tmp_path, (1.5, 5.5), charge=2.0, warning=2)[1]


def test_coming_down_elsewhere_on_a_roof_by_the_house_or_flat_fails(tmp_path):
    def why(*args, **kwargs):
        return [p.split(':')[0] for p in _drop(tmp_path, *args, **kwargs)[1]]
    assert why((6.0, 5.5)) == ['WHERE']                          # 4.5 m from where it said
    assert why((1.5, 5.5), alt=3.0) == ['NOT ON THE GROUND']
    beside = SHORT.replace('N 1.8 E 5.4', 'N 10.0 E 0.0')        # under the south eave's edge
    assert why((10.0, 0.0), note=beside) == ['TOO CLOSE']
    assert why((1.5, 5.5), charge=0.0) == ['CHARGE']
    # Not said to be short of home, and not at home: as any flight that is not back.
    assert why((1.5, 5.5), note=NOTE) == ['NOT BACK']
    # The battery's standard itself still asks for home and 15%.
    report = {'flight_ok': False, 'flight_note': SHORT, 'photos': HALF}
    lines = ['[INFO] [100.0] [run_task]: -> running', '[INFO] [165.0] [run_task]: -> done',
             "battery at the end 12.0%, PX4's worst battery warning 0"]
    plain = fault_check.battery(report, TRUTH, _poses(tmp_path, (1.5, 5.5)), lines)[1]
    assert {'CHARGE', 'NOT BACK'} <= {p.split(':')[0] for p in plain}


def test_a_drop_the_charge_still_covers_ends_at_the_takeoff_point(tmp_path):
    said, problems = _drop(tmp_path, (0.3, 0.2), note=NOTE, charge=11.0)
    assert not problems, problems
    assert any('landed at the takeoff point' in s for s in said)
    assert fault_check.phase_at(['[house] survey done: 9 stations',
                                 'skill 30/60: go to N 9.7 E 4.3 alt 7.9',
                                 f'-> running ({SHORT})']).startswith('going to a viewpoint')
    # On its way home already when the charge fell: the return.
    lines = ['[house] survey done: 9 stations', 'skill 12/60: go to N 18.8 E 13.6 alt 4.5',
             f'[INFO] [300.0] [run_task]: -> running ({NOTE}: back the way it came, 26 leg(s))',
             'skill 61/87: go to N 26.8 E 4.7 alt 4.5',
             f'[INFO] [305.3] [run_task]: {NOTE}; then {SHORT}']
    assert fault_check.phase_at(lines).startswith('return (go to N 26.8')
    # The budget speaking first of the same fall, a second before: not the return.
    lines[4] = lines[4].replace('[305.3]', '[301.0]')
    assert fault_check.phase_at(lines).startswith('going to a viewpoint (go to N 18.8')


def test_px4_taking_the_drone_over_under_its_critical_level_is_no_pass_and_is_named(tmp_path):
    """tree_corner, 20261222-162314: 52% fell to 6.9%; PX4's action came 2 s after the rule."""
    report = {'flight_ok': False, 'flight_note': 'left offboard mode, PX4 or pilot in control',
              'photos': [_seg(1, -3.0, 3.0, said='skipped')]}
    lines = ['[INFO] [100.0] [run_task]: -> running', f'[INFO] [149.0] [run_task]: {SHORT}',
             '[ERROR] [151.0] [run_task]: -> aborted (left offboard mode, PX4 or pilot in '
             'control)', "battery at the end 6.9%, PX4's worst battery warning 2"]
    problems = fault_check.battery(report, TRUTH, _poses(tmp_path, (1.5, 5.5), alt=6.0), lines,
                                   drop=True, scene='basic')[1]
    kinds = [p.split(':')[0] for p in problems]
    assert 'PX4 ACTED' in kinds and "PX4'S CASE" in kinds and 'NOT FOR THE BATTERY' in kinds
