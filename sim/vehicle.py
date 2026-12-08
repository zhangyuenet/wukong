#!/usr/bin/env python3
# Copyright 2026 Yue Zhang
# SPDX-License-Identifier: Apache-2.0
"""
Generate the simulated drone of sensor class A+D: x500_wukong.

    python3 sim/vehicle.py      # -> sim/generated/models/ (scripts/sim.sh runs it)

PX4's x500 with sensors taken from PX4's own models at generation time, so none
of PX4's model files are copied into this repository (docs/OBSTACLE_AVOIDANCE.md,
section 3, class A+D; docs/PLAN.md, M4, 2026-12-04):

  forward  the OAK-D Lite of PX4's x500_depth, unchanged: colour camera and stereo
           depth (/depth_camera), at the same place;
  down     the OAK-D Lite's stereo depth again (/depth_down/image), behind the
           body and pointing straight down, its long side along the body. Its
           optical frame (x right, y down, z forward) is the body's FRD frame:
           x forward, y right, z down. The landing skids and the gimbal stay out
           of its view;
  gimbal   PX4's three-axis gimbal of x500_gimbal, its camera set like today's
           photo camera (1920 x 1080, 69 deg wide) so that photos compare, at
           5 frames a second. PX4 drives it (MNT_MODE_OUT 2, airframe 4019) and
           reads its attitude from a link named camera_link: the gimbal keeps
           that name, and the OAK-D's link is renamed.

The models are written to sim/generated/models/: x500_wukong and the three parts
it includes. 生成 A+D 类仿真机型：PX4 的 x500 加前视 OAK-D、朝下的深度相机和三轴云台
照相机。传感器在生成时取自 PX4 自己的模型，不复制进本仓库。
"""

import argparse
import math
import os
import sys
from typing import List, Optional
import xml.etree.ElementTree as ET

HERE = os.path.dirname(os.path.abspath(__file__))
PX4_MODELS = os.path.join(os.environ.get('PX4_DIR', os.path.expanduser(
    '~/wip/wukong_deps/PX4-Autopilot')), 'Tools/simulation/gz/models')
NAME = 'x500_wukong'

# Where the parts sit, in the model frame (x forward, y left, z up, metres; the
# x500's base_link is 0.24 m up). 各部件在机型坐标系中的位置。
FRONT_POSE = '.12 .03 .242 0 0 0'              # as in PX4's x500_depth
# Behind the body, below the plate; pitched down, then turned so that the image's
# long side runs along the body. 机体后部、机身板下方，朝下，图像长边沿机身方向。
DOWN_POSE = f'-.16 0 .20 0 {math.pi / 2:.6f} {math.pi / 2:.6f}'
GIMBAL_POSE = '0 0 0.26 0 0 3.14'              # as in PX4's x500_gimbal

PHOTO_WIDTH, PHOTO_HEIGHT = 1920, 1080
PHOTO_HFOV = 1.204          # rad, as the OAK-D Lite's IMX214 (geometry.RGB_X500_DEPTH)
PHOTO_RATE = 5              # frames a second: a photo needs a fresh frame, not a stream
DOWN_RATE = 10              # frames a second for the down-looking depth camera


def _read(model: str) -> ET.Element:
    path = os.path.join(PX4_MODELS, model, 'model.sdf')
    if not os.path.isfile(path):
        raise FileNotFoundError(f'{path} not found: set PX4_DIR to the PX4-Autopilot tree')
    return ET.parse(path).getroot()


def _rename_link(model: ET.Element, old: str, new: str) -> None:
    """Rename a link and every reference to it (frame ids, joints)."""
    for link in model.iter('link'):
        if link.get('name') == old:
            link.set('name', new)
    for tag in ('gz_frame_id', 'parent', 'child'):
        for el in model.iter(tag):
            if (el.text or '').strip() == old:
                el.text = new


def _set(parent: ET.Element, path: str, value: str) -> None:
    el = parent.find(path)
    if el is None:
        raise KeyError(f'{path} not found in PX4 model; has PX4 changed it?')
    el.text = value


def _sensor(model: ET.Element, name: str) -> ET.Element:
    for s in model.iter('sensor'):
        if s.get('name') == name:
            return s
    raise KeyError(f'sensor {name} not found in PX4 model; has PX4 changed it?')


def depth_front() -> ET.Element:
    """Make the forward camera: PX4's OAK-D Lite, its link renamed depth_link."""
    sdf = _read('OakD-Lite')
    model = sdf.find('model')
    model.set('name', 'wukong_depth_front')
    _rename_link(model, 'camera_link', 'depth_link')
    # Its colour camera takes photos only: at PX4's 30 frames a second of 1920 x 1080
    # the simulation ran at 0.82 of real time on the ground, 1.00 at 5 (2026-12-07).
    _set(_sensor(model, 'IMX214'), 'update_rate', str(PHOTO_RATE))
    return sdf


def depth_down() -> ET.Element:
    """Make the down-looking camera: the OAK-D Lite's stereo depth alone."""
    sdf = _read('OakD-Lite')
    model = sdf.find('model')
    model.set('name', 'wukong_depth_down')
    _rename_link(model, 'camera_link', 'depth_down_link')
    link = model.find('link')
    link.remove(_sensor(model, 'IMX214'))
    depth = _sensor(model, 'StereoOV7251')
    depth.set('name', 'depth_down')
    _set(depth, 'topic', 'depth_down/image')     # camera info: /depth_down/camera_info
    _set(depth, 'update_rate', str(DOWN_RATE))
    return sdf


def gimbal() -> ET.Element:
    """Make the gimbal: PX4's, its camera set like today's photo camera."""
    sdf = _read('gimbal')
    model = sdf.find('model')
    model.set('name', 'wukong_gimbal')
    cam = _sensor(model, 'camera')
    _set(cam, 'camera/horizontal_fov', f'{PHOTO_HFOV}')
    _set(cam, 'camera/image/width', str(PHOTO_WIDTH))
    _set(cam, 'camera/image/height', str(PHOTO_HEIGHT))
    _set(cam, 'update_rate', str(PHOTO_RATE))
    # The far clip of 15 km only costs depth precision. 15 公里的远裁剪面只会降低深度精度。
    _set(cam, 'camera/clip/far', '200')
    return sdf


def vehicle() -> str:
    """Write x500_wukong: PX4's x500 with the three parts, joined to its base_link."""
    def part(uri: str, pose: str, link: str, joint: str) -> str:
        return (f"    <include merge='true'>\n      <uri>model://{uri}</uri>\n"
                f'      <pose>{pose}</pose>\n    </include>\n'
                f'    <joint name="{joint}" type="fixed">\n'
                f'      <parent>base_link</parent>\n      <child>{link}</child>\n'
                f'      <pose relative_to="base_link">{pose}</pose>\n    </joint>\n')
    return ("<?xml version='1.0' encoding='UTF-8'?>\n"
            "<!-- Generated by sim/vehicle.py from PX4's models: do not edit. -->\n"
            f"<sdf version='1.9'>\n  <model name='{NAME}'>\n"
            "    <include merge='true'>\n      <uri>model://x500</uri>\n    </include>\n"
            + part('wukong_depth_front', FRONT_POSE, 'depth_link', 'DepthFrontJoint')
            + part('wukong_depth_down', DOWN_POSE, 'depth_down_link', 'DepthDownJoint')
            + "    <include merge='true'>\n      <uri>model://wukong_gimbal</uri>\n"
            f'      <pose>{GIMBAL_POSE}</pose>\n    </include>\n'
            '    <joint name="GimbalAttachJoint" type="fixed">\n'
            '      <parent>base_link</parent>\n      <child>cgo3_mount_link</child>\n'
            '    </joint>\n'
            '  </model>\n</sdf>\n')


def _config(name: str) -> str:
    return ("<?xml version='1.0'?>\n<model>\n"
            f'  <name>{name}</name>\n  <version>1.0</version>\n'
            '  <sdf version="1.9">model.sdf</sdf>\n'
            '  <description>Generated by wukong sim/vehicle.py from PX4 models.</description>\n'
            '</model>\n')


def write(out: str) -> List[str]:
    """Write the four models under out/; return their directories."""
    parts = {'wukong_depth_front': depth_front(), 'wukong_depth_down': depth_down(),
             'wukong_gimbal': gimbal()}
    dirs = []
    for name, sdf in parts.items():
        d = os.path.join(out, name)
        os.makedirs(d, exist_ok=True)
        ET.indent(sdf)
        text = ET.tostring(sdf, encoding='unicode')
        with open(os.path.join(d, 'model.sdf'), 'w', encoding='utf-8') as f:
            f.write("<?xml version='1.0' encoding='UTF-8'?>\n"
                    "<!-- Generated by sim/vehicle.py from PX4's models: do not edit. -->\n"
                    + text + '\n')
        with open(os.path.join(d, 'model.config'), 'w', encoding='utf-8') as f:
            f.write(_config(name))
        dirs.append(d)
    d = os.path.join(out, NAME)
    os.makedirs(d, exist_ok=True)
    with open(os.path.join(d, 'model.sdf'), 'w', encoding='utf-8') as f:
        f.write(vehicle())
    with open(os.path.join(d, 'model.config'), 'w', encoding='utf-8') as f:
        f.write(_config(NAME))
    return dirs + [d]


def main(argv: Optional[List[str]] = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    ap.add_argument('--out', default=os.path.join(HERE, 'generated', 'models'))
    args = ap.parse_args(argv)
    try:
        dirs = write(args.out)
    except (FileNotFoundError, KeyError) as e:
        print(f'[vehicle] {e}', file=sys.stderr)
        return 1
    print(dirs[-1])
    return 0


if __name__ == '__main__':
    sys.exit(main())
