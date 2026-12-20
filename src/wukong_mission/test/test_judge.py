# Copyright 2026 Yue Zhang
# SPDX-License-Identifier: Apache-2.0
"""Judge and report tests with a fake AI engine."""

import io
import json

from fake_engine import FakeEngine
from PIL import Image
import pytest

from wukong_mission import llm
from wukong_mission.judge import HomeBoundary, ModelJudge, PhotoVerdict, Verdict
from wukong_mission.planner import Plan
from wukong_mission.report import summary_line, write_report


def photo(tmp_path, size=(2000, 1500)):
    p = tmp_path / 'p.jpg'
    Image.new('RGB', size, (120, 80, 40)).save(p)
    return str(p)


def test_judge_sends_a_downscaled_jpeg_and_the_question(tmp_path):
    engine = FakeEngine(PhotoVerdict(needs_attention='yes', confidence='high',
                                     findings='Leaves in the gutter.', where='left'))
    v = ModelJudge(engine).judge('check gutters', 'south gutter', 'Blocked?', photo(tmp_path))
    assert (v.needs_attention, v.confidence, v.where) == ('yes', 'high', 'left')
    (image,) = engine.images()
    assert max(Image.open(io.BytesIO(image)).size) <= llm.MAX_SIDE
    assert 'south gutter' in engine.texts() and 'Blocked?' in engine.texts()
    assert engine.asked[0]['schema'] is PhotoVerdict


def test_judge_failure_becomes_a_verdict_not_an_exception(tmp_path):
    v = ModelJudge(FakeEngine(llm.LlmError('model declined the request (cyber)'))).judge(
        'x', 'south gutter', '', photo(tmp_path))
    assert v.needs_attention == 'error' and 'no judgement' in v.findings


@pytest.mark.parametrize('answer, at', [
    (HomeBoundary(found=True, at=0.3, confidence='high', notes='a divider'), 0.3),
    (HomeBoundary(found=True, at=1.4, confidence='medium', notes='past the edge'), 1.0),
    (HomeBoundary(found=True, at=0.3, confidence='low', notes='unsure'), None),
    (HomeBoundary(found=False, at=None, confidence='high', notes='one wall'), None),
    (llm.LlmError('cannot reach the API'), None),
])
def test_a_boundary_is_given_only_when_found_with_some_confidence(tmp_path, answer, at):
    found, why = ModelJudge(FakeEngine(answer)).find_boundary(photo(tmp_path), 0.8)
    assert found == at and why


def test_report(tmp_path):
    verdicts = [Verdict('south gutter', str(tmp_path / 'a.jpg'), 'yes', 'high', 'Leaves.'),
                Verdict('north gutter', str(tmp_path / 'b.jpg'), 'no', 'high', 'Clean.'),
                Verdict('east side', str(tmp_path / 'c.jpg'), 'error', 'low', 'no judgement')]
    assert summary_line(verdicts) == ('Needs attention: south gutter. '
                                      'Could not tell: east side.')
    md = write_report(str(tmp_path), 'check gutters', Plan('check', []), True, '', verdicts)
    text = open(md, encoding='utf-8').read()
    assert '![south gutter](a.jpg)' in text and 'needs attention' in text
    data = json.load(open(tmp_path / 'report.json', encoding='utf-8'))
    assert data['flight_ok'] and len(data['photos']) == 3


def test_summary_when_nothing_could_be_judged():
    v = [Verdict('south gutter', 'a.jpg', 'unclear', 'low', '(offline)')]
    assert summary_line(v) == 'No photo could be judged: south gutter.'
    assert summary_line([]) == 'No photos were taken.'


def test_a_flight_ended_before_its_photos_were_planned_says_nothing_was_inspected():
    from wukong_mission.inspection import WHOLE_HOME
    v = [Verdict(WHOLE_HOME, '', 'skipped', 'low', 'not inspected: ...',
                 extra={'gutter': WHOLE_HOME, 'segment': 1, 'segments': 1})]
    assert summary_line(v) == ('No segment could be judged. Not inspected: every gutter of '
                               'the home (the flight ended before its photos were planned).')


def test_segment_summary():
    def seg(g, i, a):
        extra = {'gutter': g, 'segment': i, 'segments': 4}
        return Verdict(f'{g} {i}', 'x.jpg', a, 'high', '', extra=extra)
    v = [seg('south gutter', 2, 'yes'), seg('south gutter', 4, 'yes'),
         seg('south gutter', 1, 'no'), seg('north gutter', 3, 'unclear')]
    assert summary_line(v) == ('Needs cleaning: south gutter segments 2, 4. '
                               'Could not tell: north gutter segment 3.')
    assert summary_line([seg('north gutter', 1, 'no')]) == 'No gutter segment needs cleaning.'
    assert summary_line([seg('north gutter', 1, 'unclear')]).startswith('No segment could')
    # Seen from the side only: never "no segment needs cleaning".
    # 只从侧面看过的段：不能说“没有需要清理的段”。
    assert summary_line([seg('north gutter', 1, 'no'), seg('north gutter', 2, 'partly')]) == (
        'No segment inspected in full needs cleaning. Only partly inspected, from the side, '
        'nothing seen: north gutter segment 2.')


def test_crop_box_covers_the_segment_from_the_viewpoint():
    from wukong_mission.gutter_task import crop_box
    from wukong_mission.inspection import PhotoTarget
    # South gutter segment of the basic house, photographed from 4.5 m south, facing north.
    t = PhotoTarget('s', 'south gutter', 2, 4, (10.4, -2.75), (10.4, 0.0), 2.7,
                    (5.9, -1.375, 3.3))
    pose = (5.9, -1.375, 3.3, 0.0, 0.0, 0.0)
    (left, top, right, bottom), (u0, u1) = crop_box(t, pose)
    assert 0 <= left < right <= 1920 and 0 <= top < bottom <= 1080
    assert 0 < u0 < u1 < right - left        # neighbours' strips on both sides
    # Segment of 2.75 m at 4.5 m: ~0.6 rad wide, ~860 px with f ~ 1404 px.
    assert 700 < u1 - u0 < 1000


def test_crop_box_allows_for_the_altitude_estimate():
    # The vehicle 0.45 m lower than it believes sees the gutter as if it were
    # 0.45 m higher: still inside the crop. 飞机实际比估计低 0.45 米，看到的水槽
    # 相当于高了 0.45 米，仍在裁剪框内。
    from wukong_mission.gutter_task import crop_box
    from wukong_mission.inspection import PhotoTarget
    from wukong_perception.geometry import project, RGB_X500_DEPTH
    t = PhotoTarget('s', 'south gutter', 2, 4, (10.4, -2.75), (10.4, 0.0), 2.7,
                    (5.9, -1.375, 3.6))
    pose = (5.9, -1.375, 3.6, 0.0, 0.0, 0.0)
    (left, top, right, bottom), _ = crop_box(t, pose)
    for dz in (-0.45, 0.0, 0.45):
        _, v, _ = project([[10.4, -1.375, 2.7 + dz]], RGB_X500_DEPTH, pose)[0]
        assert top <= v <= bottom


def test_a_crop_from_above_allows_for_the_position_and_altitude_estimates():
    # From 1 m out and 3.2 m up, 72 deg down: the gutter stays inside the crop with
    # the vehicle 0.45 m off in height or 0.5 m off across the gutter.
    # 从外 1 米、高 3.2 米、向下 72 度拍：高度差 0.45 米或横向差 0.5 米时，水槽仍在裁剪框内。
    import math
    from wukong_mission.gutter_task import crop_box
    from wukong_mission.inspection import PhotoTarget
    from wukong_perception.geometry import photo_project
    t = PhotoTarget('s', 'south gutter', 2, 4, (10.4, -2.75), (10.4, 0.0), 2.7,
                    (9.4, -1.375, 5.9), gimbal_pitch=-72.0)
    pose = (9.4, -1.375, 5.9, 0.0, 0.0, 0.0, math.radians(-72.0), 0.0)
    (left, top, right, bottom), _ = crop_box(t, pose)
    for dn, dz in ((0.0, -0.45), (0.0, 0.45), (-0.5, 0.0), (0.5, 0.0)):
        _, v, _ = photo_project([[10.4 + dn, -1.375, 2.7 + dz]], pose)[0]
        assert top <= v <= bottom


def test_report_lists_segments_without_photo(tmp_path):
    extra = {'gutter': 'north gutter', 'segment': 2, 'segments': 3}
    v = [Verdict('north gutter segment 2 of 3', '', 'skipped', 'low',
                 'not inspected: the flight ended before this photo', extra=extra)]
    md = write_report(str(tmp_path), 'check gutters', Plan('check', []), False,
                      'skill 9 timed out', v)
    text = open(md, encoding='utf-8').read()
    assert 'not inspected' in text and '![' not in text
    assert 'did not complete (skill 9 timed out)' in text


def test_report_lists_a_segment_set_aside_as_not_inspected_and_of_its_eave(tmp_path):
    # Gazebo, tree_front_prior (2026-12-07): a segment with no viewpoint was listed
    # as "Could not tell" and as "1 of 1".
    from wukong_mission.inspection import Skipped
    from wukong_mission.report import skipped_extra
    seg = Skipped('lower south gutter segment 1 of 2', 'lower south gutter', 1,
                  (11.785, 6.674), (11.785, 9.074), 'no safe viewpoint that can see it', 2,
                  2.9)
    v = [Verdict(seg.label, '', 'skipped', 'low', f'not inspected: {seg.reason}',
                 extra=skipped_extra(seg))]
    # Which gutter, where the garage's and the house's share a line seen from above
    # (Gazebo, tree_front_prior, 2026-12-08): its height, as a photo's.
    assert v[0].extra['height'] == 2.9
    assert skipped_extra(seg, ground=0.1)['height'] == pytest.approx(2.8)
    v.append(Verdict('lower south gutter segment 2 of 2', 'x.jpg', 'yes', 'medium', 'Leaves.',
                     extra={'gutter': 'lower south gutter', 'segment': 2, 'segments': 2}))
    assert summary_line(v) == ('Needs cleaning: lower south gutter segment 2. '
                               'Not inspected: lower south gutter segment 1.')
    md = write_report(str(tmp_path), 'check gutters', Plan('check', []), True, '', v)
    text = open(md, encoding='utf-8').read()
    assert '| lower south gutter | 1 of 2 | not inspected |' in text
    # Nothing else inspected: said so.
    assert summary_line(v[:1]) == (
        'No segment could be judged. Not inspected: lower south gutter segment 1.')


def test_report_counts_the_pieces_of_eave_not_measured_and_says_where_each_lies(tmp_path):
    # The owner's scene (2026-12-11): pieces of the roof's lower edge too short or
    # broken to measure as eaves, reported not inspected.
    from wukong_mission.inspection import EAVE_PIECES, Skipped
    from wukong_mission.report import skipped_extra
    pieces = [Skipped(f'eave piece {k} of 2', EAVE_PIECES, k, (1.0, 2.0), (1.0, 3.0),
                      f"1.0 m of the roof's lower edge, 6.1 m up, on the {side} side of the house",
                      2, 6.4, points=[(1.0, 2.0), (1.0, 2.2)])
              for k, side in ((1, 'north'), (2, 'east'))]
    v = [Verdict(sk.label, '', 'skipped', 'low', f'not inspected: {sk.reason}',
                 extra=skipped_extra(sk, ground=0.3)) for sk in pieces]
    assert v[0].extra['edge'] == [[1.0, 2.0], [1.0, 2.2]]
    v.append(Verdict('south gutter segment 1 of 1', 'x.jpg', 'yes', 'high', 'Leaves.',
                     extra={'gutter': 'south gutter', 'segment': 1, 'segments': 1}))
    assert summary_line(v) == ('Needs cleaning: south gutter segment 1. Not inspected: '
                               '2 pieces of eave too short or broken to measure.')
    text = open(write_report(str(tmp_path), 'check gutters', Plan('check', []), True, '', v),
                encoding='utf-8').read()
    assert "| eave pieces | 2 of 2 | not inspected | low | not inspected: 1.0 m of the roof's " \
        'lower edge, 6.1 m up, on the east side of the house |' in text


def test_a_crop_from_above_holds_both_ends_of_a_gutter_seen_askew():
    # Facing the middle from 0.8 m along the eave, 1 m out: the gutter runs across
    # the picture at a slant, and both of its ends must be inside the rows.
    # 沿屋檐偏 0.8 米、离水槽 1 米朝段中点看：水槽在画面中是斜的，两端都要在行范围内。
    import math
    from wukong_mission.gutter_task import crop_box
    from wukong_mission.inspection import PhotoTarget
    from wukong_perception.geometry import photo_project
    vp = (9.4, -0.6, 5.9)
    heading = math.atan2(-1.375 - vp[1], 10.4 - vp[0])
    t = PhotoTarget('s', 'south gutter', 2, 4, (10.4, -2.75), (10.4, 0.0), 2.7, vp,
                    gimbal_pitch=-72.0)
    pose = (*vp, heading, 0.0, 0.0, math.radians(-72.0), 0.0)
    (left, top, right, bottom), _ = crop_box(t, pose)
    for end in ((10.4, -2.75), (10.4, 0.0)):
        _, v, _ = photo_project([[*end, 2.7]], pose)[0]
        assert top <= v <= bottom
