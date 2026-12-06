# Copyright 2026 Yue Zhang
# SPDX-License-Identifier: Apache-2.0
"""Judging one photo: what part of it was judged, and boundaries between homes."""

import math

import pytest
from wukong_flight.skills import Limits
from wukong_mission.gutter_task import apply_boundaries, GutterRequest
from wukong_mission.house_task import HouseTask
from wukong_mission.inspection import PhotoTarget
from wukong_mission.judge import Verdict
from wukong_mission.report import summary_line
from wukong_mission.world import WorldMap

# Facing north from 4.5 m south of a gutter running east-west at north 10.5:
# east is to the right in the picture. 面朝正北，东在画面右侧。
POSE = (6.0, 0.0, 6.2, 0.0, 0.0, 0.0)


class _Judge:
    """Says the gutter is fine; sees a boundary between homes where it is told to."""

    def __init__(self, boundary=None):
        self.boundary = boundary
        self.asked = []
        self.questions = []

    def judge(self, instruction, label, question, path):
        self.asked.append(path)
        self.questions.append(question)
        return Verdict(label, path, 'no', 'high', 'clean')

    def find_boundary(self, path, home_position):
        self.home_position = home_position
        return self.boundary, 'wall colour changes'


def _photo(tmp_path):
    from PIL import Image
    path = str(tmp_path / 'photo_01.jpg')
    Image.new('RGB', (1920, 1080), (120, 120, 120)).save(path)
    return path


def _task(judge):
    w = WorldMap('test', (), Limits(), 69, 42, search_radius=30.0)
    return HouseTask(w, GutterRequest('x', 'nearest', []), (0.0, 0.0), '/tmp', judge, 'x')


def _target(start=(10.5, -2.0), end=(10.5, 2.0), home=None, claim=None):
    return PhotoTarget('s1', 'south gutter', 1, 3, start, end, 5.3, (6.0, 0.0, 6.2), home,
                       claim)


def test_segment_not_in_the_picture_is_not_inspected(tmp_path):
    judge = _Judge()
    behind = _target(start=(1.0, -2.0), end=(1.0, 2.0))      # behind the camera
    v = _task(judge)._inspect_one('s1', _photo(tmp_path), behind, POSE, 0.0)
    assert v.needs_attention == 'skipped' and not judge.asked   # not judged from the whole photo


def test_report_says_what_was_judged_and_from_where(tmp_path):
    v = _task(_Judge())._inspect_one('s1', _photo(tmp_path), _target(), POSE, 123.0)
    x = v.extra
    assert v.needs_attention == 'partly'
    assert x['from'] == pytest.approx([10.5, -2.0], abs=0.06)
    assert x['to'] == pytest.approx([10.5, 2.0], abs=0.06)
    assert x['t'] == 123.0 and x['pose'] == list(POSE)
    assert 0 < x['columns'][0] < 960 < x['columns'][1] < 1920
    # Seen from the side, nothing found: partly inspected, and the report says why.
    # 从侧面看、没发现问题：报“部分检查”，并说明原因。
    assert x['view'] == 'level' and 'only partly inspected' in v.findings
    assert x['bottom_shown'] == 0.0


def test_a_photo_from_above_is_cropped_across_the_gutter_and_asked_about_its_inside(tmp_path):
    import math
    from wukong_mission.gutter_task import ABOVE_QUESTION, crop_box
    # 1 m out from the gutter, 3.2 m above it, facing it, the gimbal 72 deg down.
    # 离水槽 1 米、高出 3.2 米、朝向水槽，云台向下 72 度。
    target = PhotoTarget('s1', 'south gutter', 1, 3, (10.5, -2.0), (10.5, 2.0), 5.3,
                         (9.5, 0.0, 8.5), gimbal_pitch=-72.0)
    pose = (9.5, 0.0, 8.5, 0.0, 0.0, 0.0, math.radians(-72.0), 0.0)
    (left, top, right, bottom), _ = crop_box(target, pose)
    assert top < 540 < bottom and bottom - top > 200          # rows across the gutter
    judge = _Judge()
    v = _task(judge)._inspect_one('s1', _photo(tmp_path), target, pose, 0.0)
    assert judge.questions == [ABOVE_QUESTION]
    assert v.needs_attention == 'no' and v.extra['view'] == 'above'
    assert v.extra['bottom_shown'] > 0.5
    assert v.extra['from'] == pytest.approx([10.5, -2.0], abs=0.06)


def test_boundary_seen_keeps_only_the_home_side(tmp_path):
    judge = _Judge(boundary=0.5)
    # Home to the west (left), the plan's party wall at east 1.0, 1 m short of the
    # segment's end. 目标户在西侧（左），计划的共用墙在东 1.0。
    t = _target(home=(10.5, -4.0), claim=((10.5, -2.0), (10.5, 1.0)))
    v = _task(judge)._inspect_one('s1', _photo(tmp_path), t, POSE, 0.0)
    assert judge.home_position < 0.1                          # told the home is to the left
    assert v.needs_attention == 'partly'
    assert v.extra['to'][1] == pytest.approx(0.0, abs=0.1)   # cut at the boundary seen
    assert v.extra['boundary'] == pytest.approx([10.5, 0.0], abs=0.1)
    assert "this home's side" in v.findings


def test_a_home_side_cut_short_is_judged_with_only_the_usual_context(tmp_path):
    # Gazebo: the boundary was seen 84% across a segment that ran 1.5 m past
    # the party wall, and the crop showed the neighbour's 84% darkened; their
    # debris there was reported. Gazebo 中分界在段的 84% 处（段延伸到共用墙外 1.5 米），
    # 裁剪图里邻居那 84% 只是调暗，结果把邻居家的杂物报告了出来。
    from PIL import Image
    from wukong_mission.gutter_task import CONTEXT, crop_box
    judge = _Judge(boundary=0.85)
    t = _target(home=(10.5, 4.0), claim=((10.5, -2.0), (10.5, 2.0)))   # home to the east
    v = _task(judge)._inspect_one('s1', _photo(tmp_path), t, POSE, 0.0)
    assert v.needs_attention == 'partly' and "this home's side" in v.findings
    (left, _, right, _), (u0, u1) = crop_box(t, POSE)
    seg = u1 - u0
    c0, c1 = v.extra['columns']
    assert c1 - c0 == pytest.approx(0.15 * seg, abs=0.03 * seg)       # what is judged
    with Image.open(judge.asked[-1]) as crop:
        width = crop.size[0]
    assert width == pytest.approx(c1 - c0 + 2 * CONTEXT * seg, abs=0.02 * seg)
    assert width < 0.4 * (right - left)                   # not the whole segment, darkened


def test_a_whole_segment_is_cropped_as_before(tmp_path):
    from PIL import Image
    from wukong_mission.gutter_task import crop_box
    judge = _Judge()
    _task(judge)._inspect_one('s1', _photo(tmp_path), _target(), POSE, 0.0)
    (left, _, right, _), _ = crop_box(_target(), POSE)
    with Image.open(judge.asked[-1]) as crop:
        assert crop.size[0] == right - left


def test_no_boundary_seen_keeps_only_the_claim(tmp_path):
    t = _target(home=(10.5, -4.0), claim=((10.5, -2.0), (10.5, 1.0)))
    v = _task(_Judge())._inspect_one('s1', _photo(tmp_path), t, POSE, 0.0)
    assert v.needs_attention == 'partly'
    assert v.extra['from'][1] == pytest.approx(-2.0, abs=0.1)
    assert v.extra['to'][1] == pytest.approx(1.0, abs=0.1)   # not past the party wall as read


def test_stretch_past_the_boundary_is_the_neighbours(tmp_path):
    judge = _Judge(boundary=0.02)                             # at the left edge
    t = _target(home=(10.5, -5.0), claim=((10.5, -2.0), (10.5, 2.0)))  # home further left
    v = _task(judge)._inspect_one('s1', _photo(tmp_path), t, POSE, 0.0)
    assert v.needs_attention == 'neighbour' and not judge.asked


def test_boundary_at_the_homes_own_point_is_in_doubt(tmp_path):
    judge = _Judge(boundary=0.6)                              # about east +0.4
    t = _target(home=(10.5, 0.5), claim=((10.5, -2.0), (10.5, 2.0)))
    v = _task(judge)._inspect_one('s1', _photo(tmp_path), t, POSE, 0.0)
    assert v.needs_attention == 'unclear' and 'in doubt' in v.findings and not judge.asked


def test_boundary_beside_the_homes_point_keeps_its_side(tmp_path):
    # Gazebo: the picture showed both the home's point and, 1.1 m away near its
    # edge, the real boundary; that is not a contradiction. Gazebo 中画面里同时有目标户
    # 的参考点和 1.1 米外靠边的真实分界，这并不矛盾。
    judge = _Judge(boundary=0.07)                             # about east -1.7
    t = _target(home=(10.5, 0.0), claim=((10.5, -2.0), (10.5, 2.0)))
    v = _task(judge)._inspect_one('s1', _photo(tmp_path), t, POSE, 0.0)
    assert v.needs_attention == 'partly'
    assert v.extra['from'][1] == pytest.approx(-1.7, abs=0.15)
    assert v.extra['to'][1] == pytest.approx(2.0, abs=0.1)


def test_end_unit_ignores_a_boundary_toward_the_rows_end(tmp_path):
    # Gazebo: the row's end corner was taken for a boundary, cutting 0.6 m off.
    # Gazebo 中把整排尽头的转角当成了分界，截掉了 0.6 米。
    judge = _Judge(boundary=0.8)                              # about east +1.2
    t = _target(home=(10.5, -4.0), claim=((10.5, -2.0), (10.5, 2.0)))
    t.walls = (True, False)                                   # the row ends to the east
    v = _task(judge)._inspect_one('s1', _photo(tmp_path), t, POSE, 0.0)
    assert v.needs_attention == 'partly' and 'boundary' not in v.extra
    assert v.extra['to'][1] == pytest.approx(2.0, abs=0.1)


def _v(label, frm, to, said='no', boundary=None):
    x = {'gutter': 'south gutter', 'segment': int(label[1]), 'segments': 3, 'from': frm,
         'to': to, 'home': [10.5, 0.0]}
    if boundary:
        x['boundary'] = boundary
    return Verdict(label, '', said, 'high', 'clean', extra=x)


def test_a_boundary_seen_in_one_photo_bounds_the_others():
    a = _v('s1', [10.5, 1.0], [10.5, 3.25], boundary=[10.5, 3.25])
    b = _v('s2', [10.5, 2.5], [10.5, 4.5])                    # partly past it
    c = _v('s3', [10.5, 3.5], [10.5, 6.0])                    # wholly past it
    d = _v('s4', [10.5, -3.0], [10.5, 0.5])                   # the other way: untouched
    apply_boundaries([a, b, c, d])
    assert a.needs_attention == 'no' and d.needs_attention == 'no'
    assert b.needs_attention == 'unclear' and b.extra['to'] == pytest.approx([10.5, 3.25])
    assert c.needs_attention == 'neighbour'


def test_report_keeps_neighbours_stretches_apart():
    a = _v('s1', [10.5, 1.0], [10.5, 3.0])
    c = _v('s3', [10.5, 3.5], [10.5, 6.0], said='neighbour')
    line = summary_line([a, c])
    assert line.startswith('No gutter segment needs cleaning.')
    assert "Left out as the neighbour's: south gutter segment 3." in line
    assert 'Could not tell' not in line
    assert math.isfinite(len(line))


def test_matching_gutters_by_direction():
    from wukong_mission.gutter_task import matching_gutters
    from wukong_perception.geometry import Eave
    # A house turned 60 deg: its eaves face 330 (northwest) and 150 (southeast).
    eaves = [Eave('northwest gutter', (19.5, -1.0), (12.5, 11.1), 2.7, 330.0),
             Eave('southeast gutter', (12.5, 0.9), (5.5, 13.0), 2.7, 150.0)]
    names = sorted(e.name for e in eaves)
    assert matching_gutters(eaves, []) is None
    assert matching_gutters(eaves, ['north']) == ['northwest gutter']   # 30 deg off
    assert matching_gutters(eaves, ['south']) == ['southeast gutter']
    assert sorted(matching_gutters(eaves, ['east', 'west'])) == names


def test_a_gimbal_once_reported_is_there_even_when_the_last_report_is_late():
    # Heavy perception in a worker thread once held PX4's reports back for over a
    # second; the photos were then planned from the side. 后台线程的计算曾让报告延迟
    # 超过一秒，拍照被规划成从侧面拍。
    class _Link:
        gimbal_seen = True

    class _Node:
        link = _Link()

    t = _task(_Judge())
    assert not t.has_gimbal()              # no vehicle to ask
    t._node = _Node()
    assert t.has_gimbal()
    _Link.gimbal_seen = False
    assert not t.has_gimbal()
    t.gimbal = True                        # said so, as the offline check does
    assert t.has_gimbal()


class _Camera:
    """Stands in for a DepthCamera: answers a capture at once, or later (done kept)."""

    def __init__(self, ready=True, ok=True):
        self.ready, self.ok, self.asked, self.waiting = ready, ok, [], None

    def capture(self, label, pose, done):
        self.asked.append(label)
        self.waiting = done


def test_a_scan_takes_both_depth_cameras_and_is_done_when_both_are():
    from wukong_mission.gutter_task import DOWN_LABEL
    t = _task(_Judge())
    t.depth, t.down = _Camera(), _Camera()
    said = []
    t._scan('roof ring station 3', (1.0, 2.0, 9.0, 0.0), said.append)
    assert t.depth.asked == ['roof ring station 3']
    assert t.down.asked == ['roof ring station 3' + DOWN_LABEL]
    t.depth.waiting(False)                       # the forward camera saw nothing (sky)
    assert said == []
    t.down.waiting(True)
    assert said == [True]                        # the down camera saw the roof


def test_without_the_down_camera_a_scan_is_the_forward_camera_s_alone():
    t = _task(_Judge())
    t.depth, t.down = _Camera(), _Camera(ready=False)    # its camera info never came
    said = []
    t._scan('look around 1', (0.0, 0.0, 6.0, 0.0), said.append)
    assert t.down.asked == [] and not t.has_down_camera()
    t.depth.waiting(True)
    assert said == [True]
