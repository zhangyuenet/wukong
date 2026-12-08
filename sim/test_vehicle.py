# Copyright 2026 Yue Zhang
# SPDX-License-Identifier: Apache-2.0
"""
Tests for the class A+D vehicle generated from PX4's models (sim/vehicle.py).

    python3 -m pytest sim/test_vehicle.py
"""

import os
import sys
import xml.etree.ElementTree as ET

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import pytest  # noqa: E402
import vehicle  # noqa: E402

pytestmark = pytest.mark.skipif(not os.path.isdir(vehicle.PX4_MODELS),
                                reason='PX4 models not installed')


@pytest.fixture(scope='module')
def models(tmp_path_factory):
    out = tmp_path_factory.mktemp('models')
    vehicle.write(str(out))
    return {name: ET.parse(out / name / 'model.sdf').getroot()
            for name in ('x500_wukong', 'wukong_depth_front', 'wukong_depth_down',
                         'wukong_gimbal')}


def _links(root):
    return [link.get('name') for link in root.iter('link')]


def test_no_two_parts_share_a_link_name(models):
    # Merged into one model, a repeated link name breaks it; PX4's x500 has
    # base_link and rotor_0..3. 合并到一个机型后，重名的 link 会出错。
    x500 = ET.parse(os.path.join(vehicle.PX4_MODELS, 'x500_base', 'model.sdf')).getroot()
    names = _links(x500) + [n for part in ('wukong_depth_front', 'wukong_depth_down',
                                           'wukong_gimbal') for n in _links(models[part])]
    assert len(names) == len(set(names))
    # PX4 reads the gimbal's attitude from its camera_link. PX4 从 camera_link 读云台姿态。
    assert 'camera_link' in _links(models['wukong_gimbal'])
    assert 'camera_link' not in _links(models['wukong_depth_front'])


def test_each_joint_holds_a_link_that_exists(models):
    links = set(_links(models['wukong_depth_front']) + _links(models['wukong_depth_down'])
                + _links(models['wukong_gimbal']))
    for joint in models['x500_wukong'].iter('joint'):
        assert joint.find('child').text in links


def test_the_sensors(models):
    def sensors(root):
        return {s.get('name'): s for s in root.iter('sensor')}
    front = sensors(models['wukong_depth_front'])
    assert front['StereoOV7251'].find('topic').text == 'depth_camera'     # as x500_depth
    assert front['IMX214'].find('gz_frame_id').text == 'depth_link'
    assert front['IMX214'].find('update_rate').text == str(vehicle.PHOTO_RATE)  # photos only
    assert front['StereoOV7251'].find('update_rate').text == '30'           # depth as PX4's
    down = sensors(models['wukong_depth_down'])
    assert set(down) == {'depth_down'}                                     # no colour camera
    assert down['depth_down'].find('topic').text == 'depth_down/image'
    photo = sensors(models['wukong_gimbal'])['camera']
    assert float(photo.find('camera/horizontal_fov').text) == vehicle.PHOTO_HFOV
    assert photo.find('camera/image/width').text == '1920'


def test_the_down_camera_points_straight_down(models):
    # Pitched 90 deg, then turned 90 deg: optical axis down, image right forward.
    # 先俯仰 90 度再偏航 90 度：光轴朝下，图像右侧朝前。
    pose = [p for p in models['x500_wukong'].iter('include')
            if p.find('uri').text == 'model://wukong_depth_down'][0].find('pose').text
    x, y, z, roll, pitch, yaw = (float(v) for v in pose.split())
    assert x < -0.1 and roll == 0.0
    assert pitch == pytest.approx(1.5708, abs=1e-4) and yaw == pytest.approx(1.5708, abs=1e-4)
