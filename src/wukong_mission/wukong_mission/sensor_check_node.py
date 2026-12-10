# Copyright 2026 Yue Zhang
# SPDX-License-Identifier: Apache-2.0
"""
Fly the class A+D sensors once in a simulated scene and check them against its truth.

    SIM_MODEL=gz_x500_wukong SCENARIO=basic_below_lip ./scripts/sim.sh      # terminal 1
    ros2 run wukong_mission sensor_check --scenario basic_below_lip [--judge]

Simulation only, and not autonomy: the route is computed from the scene's truth
(docs/PLAN.md M4, step 3, the gimbal and the down-looking camera). It picks the
target gutter's piece of debris below the lip, preferring the side facing the
takeoff point, climbs above everything, flies over to a point OUT metres out from
it (--view-out), comes straight down to ABOVE metres over the lip (--view-above), and
there:

  - takes a frame with the down-looking depth camera and measures how far its
    points lie from the true surfaces (the ground and the world's meshes);
  - turns the gimbal to look at the gutter and takes a photo; draws the gutter's
    true lip and bottom on a copy, to see that the projection lines up; says how
    far down the photo looked across the gutter and how far the debris needs;
  - with --judge, asks Claude whether the gutter in the photo needs cleaning;

then climbs back up the same column and flies home. Writes check.json, the
photos and the down camera's points to log/sensor_check/<time>/. With --poses (the
true poses sim/truth_pose.py records meanwhile), it also says how far PX4's
estimate was from the truth, and checks both cameras again from the true pose:
what is left then is the cameras' own error. The scene's truth is relative to
where the drone was spawned: fly the check in a freshly started simulation, since
a landing ends where PX4's estimate puts home, not exactly there; with --poses it
refuses to take off more than START_TOLERANCE from the spawn point. 场景真值以出生点为
原点：请在新启动的仿真中检查，降落点不一定正好回到出生点。 仅用于仿真，不是自主飞行：按场景真值算出航线，
飞到一处低于外沿的杂物外上方，检查下视深度相机和云台照相机。
"""

import argparse
import json
import math
import os
import sys
import time
from typing import List, Optional, Sequence, Tuple

import numpy as np
import rclpy
from rclpy.signals import SignalHandlerOptions
from rclpy.utilities import remove_ros_args
from wukong_flight.mission import MissionConfig, PlanRejected
from wukong_flight.mission_node import MissionNode, spin_mission
from wukong_flight.pose_history import PX4_CLOCK
from wukong_flight.skills import describe, GoTo, Limits, ReturnHome, Scan, Takeoff, TakePhoto
from wukong_perception.depth_camera import DepthCamera
from wukong_perception.geometry import body_to_ned, gimbal_view, project, RGB_GIMBAL

LIP = 0.13            # m, the lip's top above the gutter's bottom (sim/buildings.py)
FLAT_WIDTH = 0.13     # m, across debris lying on the bottom (sim/buildings.py)
OUT = 1.0             # m out from the gutter, horizontally
ABOVE = 3.0           # m above the lip
CLEARANCE = 6.0       # m above the highest gutter for the level legs
START_TOLERANCE = 0.3  # m from the spawn point at takeoff, checked with --poses
QUESTION = ('This photo looks down at a roof gutter from above and outside the house. Is '
            'there anything lying in the gutter channel (leaves, silt, debris) that means it '
            'needs cleaning? Answer unclear only if the inside of the gutter cannot be seen.')


def choose_target(truth: dict) -> Tuple[dict, dict]:
    """Return (gutter, piece of debris below the lip): facing the takeoff point, the longest."""
    best, key = None, None
    for g in truth['gutters']:
        if not g.get('target', True):
            continue
        b = math.radians(g['side_bearing_deg'])
        out = (math.cos(b), math.sin(b))                   # outward, (north, east)
        for d in g.get('debris', []):
            if d.get('top', 1.0) >= LIP:
                continue
            mid = [(a + c) / 2 for a, c in zip(d['from'], d['to'])]
            facing = -(mid[0] * out[0] + mid[1] * out[1]) > 0   # takeoff point outside
            k = (facing, math.dist(d['from'], d['to']))
            if key is None or k > key:
                best, key = (g, d), k
    if best is None:
        raise ValueError('the scenario has no debris below the lip (debris: below_lip)')
    return best


def viewpoint(g: dict, d: dict, out: float = OUT, above: float = ABOVE
              ) -> Tuple[Tuple[float, float], Tuple[float, float, float], float]:
    """Return the debris' middle, where to look from (north, east, altitude), the pitch."""
    b = math.radians(g['side_bearing_deg'])
    mid = ((d['from'][0] + d['to'][0]) / 2, (d['from'][1] + d['to'][1]) / 2)
    view = (mid[0] + out * math.cos(b), mid[1] + out * math.sin(b), g['height'] + LIP + above)
    return mid, view, -round(math.degrees(math.atan2(above, out)))


def plan_for(truth: dict, out: float = OUT, above: float = ABOVE) -> Tuple[list, dict]:
    """Return the skills and what they aim at."""
    g, d = choose_target(truth)
    mid, (vn, ve, alt), pitch = viewpoint(g, d, out, above)
    high = max(max(x['height'] for x in truth['gutters']) + CLEARANCE, alt)
    skills = [Takeoff(high), GoTo(vn, ve, high, look_at=mid), GoTo(vn, ve, alt, look_at=mid),
              Scan('down'), TakePhoto('gimbal', gimbal_pitch=float(pitch)),
              TakePhoto('forward'), GoTo(vn, ve, high, look_at=mid), ReturnHome()]
    return skills, {'gutter': g['name'], 'debris': d, 'view': [vn, ve, alt],
                    'gimbal_pitch_deg': pitch}


def repose(points: np.ndarray, est: Sequence[float], true: Sequence[float]) -> np.ndarray:
    """Move (north, east, height) points taken from pose est to where pose true puts them."""
    r_e = body_to_ned(est[4], est[5], est[3])
    r_t = body_to_ned(true[4], true[5], true[3])
    ned = np.column_stack([points[:, 0] - est[0], points[:, 1] - est[1], est[2] - points[:, 2]])
    moved = (ned @ r_e) @ r_t.T
    return np.column_stack([moved[:, 0] + true[0], moved[:, 1] + true[1], true[2] - moved[:, 2]])


def _distance_summary(dist: np.ndarray) -> dict:
    return {'points': int(len(dist)), 'median_m': round(float(np.median(dist)), 3),
            'p90_m': round(float(np.percentile(dist, 90)), 3),
            'within_5cm': round(float((dist < 0.05).mean()), 3)}


def _pose_error(est: Sequence[float], true: Sequence[float]) -> dict:
    return {'north_m': round(est[0] - true[0], 3), 'east_m': round(est[1] - true[1], 3),
            'height_m': round(est[2] - true[2], 3),
            'heading_deg': round(math.degrees((est[3] - true[3] + math.pi) % (2 * math.pi)
                                              - math.pi), 2)}


def _start(poses: str, wait: float = 10.0) -> Optional[Tuple[float, float]]:
    """Return the latest true (north, east) recorded in poses, waiting for one; None if none."""
    t0 = time.monotonic()
    while time.monotonic() - t0 < wait:
        try:
            with open(poses, encoding='utf-8') as f:
                lines = [ln for ln in f if ln.strip()]
        except OSError:
            lines = []
        if lines:
            r = json.loads(lines[-1])
            return round(r['n'], 2), round(r['e'], 2)
        time.sleep(0.5)
    return None


def surface_distance(points: np.ndarray, world: str, sim_dir: str) -> np.ndarray:
    """Distance (m) of each (north, east, height) point from the ground or the world's meshes."""
    sys.path.insert(0, sim_dir)
    import raycast
    tris = raycast.load_triangles(world)
    enu = np.column_stack([points[:, 1], points[:, 0], points[:, 2]])
    dist = np.abs(points[:, 2])
    if len(tris):
        dist = np.minimum(dist, raycast.mesh_distance(enu, tris))
    boxes = raycast.load_boxes(world)
    if len(boxes[0]):
        dist = np.minimum(dist, raycast.box_distance(enu, boxes))
    return dist


def across_down(g: dict, pose: Sequence[float], offset: Sequence[float]) -> float:
    """Degrees the camera looks down across gutter g, in the plane square to it."""
    n, e, h, yaw = pose[:4]
    cn = n + offset[0] * math.cos(yaw) - offset[1] * math.sin(yaw)
    ce = e + offset[0] * math.sin(yaw) + offset[1] * math.cos(yaw)
    ch = h - offset[2]
    un, ue = g['to'][0] - g['from'][0], g['to'][1] - g['from'][1]
    across = abs((cn - g['from'][0]) * ue - (ce - g['from'][1]) * un) / math.hypot(un, ue)
    return math.degrees(math.atan2(ch - g['height'] - LIP, across))


def draw_gutter(path: str, out: str, g: dict, d: dict, pose: Sequence[float]) -> dict:
    """Draw the gutter's true lip (white) and bottom (cyan), and the debris (red), on a copy."""
    from PIL import Image, ImageDraw
    view, off, mount = gimbal_view(pose[:6], pose[6], pose[7])
    a, b = np.array(g['from'], float), np.array(g['to'], float)
    s = np.linspace(0.0, 1.0, 200)[:, None]
    line = a + s * (b - a)
    shown = {}
    with Image.open(path) as img:
        img = img.convert('RGB')
        draw = ImageDraw.Draw(img)
        for name, z, colour in (('lip', g['height'] + LIP, (255, 255, 255)),
                                ('bottom', g['height'], (0, 255, 255))):
            uvd = project(np.column_stack([line, np.full(len(line), z)]), RGB_GIMBAL, view,
                          off, mount)
            ok = (uvd[:, 2] > 0.3) & (uvd[:, 0] >= 0) & (uvd[:, 0] < 1920) \
                & (uvd[:, 1] >= 0) & (uvd[:, 1] < 1080)
            pts = [tuple(p) for p in uvd[ok, :2]]
            if len(pts) > 1:
                draw.line(pts, fill=colour, width=3)
            shown[name] = int(ok.sum())
        ends = np.array([d['from'] + [g['height']], d['to'] + [g['height']]], float)
        uvd = project(ends, RGB_GIMBAL, view, off, mount)
        for u, v, _ in uvd:
            draw.ellipse((u - 12, v - 12, u + 12, v + 12), outline=(255, 0, 0), width=4)
        img.save(out, quality=90)
    centre = project(np.array([[*((a + b) / 2), g['height']]]), RGB_GIMBAL, view, off, mount)[0]
    return {'samples_in_view': shown, 'debris_ends_px': uvd[:, :2].round().tolist(),
            'gutter_middle_px': centre[:2].round().tolist(),
            'looked_down_deg': round(across_down(g, view, off), 1),
            'debris_shows_from_deg': round(math.degrees(math.atan2(LIP - d['top'],
                                                                   FLAT_WIDTH)), 1)}


def main(args: Optional[List[str]] = None) -> int:
    p = argparse.ArgumentParser(prog='sensor_check', description=__doc__.split('\n\n')[0])
    p.add_argument('--scenario', required=True, help='sim/generated/NAME, flying now')
    p.add_argument('--judge', action='store_true', help='ask the AI engine about the gimbal photo')
    p.add_argument('--engine', default=None, metavar='NAME[:MODEL]',
                   help='the AI engine for --judge (default: as run_task)')
    p.add_argument('--poses', default=None, metavar='JSONL',
                   help='true poses being recorded by sim/truth_pose.py, read after landing')
    p.add_argument('--out', default=None)
    p.add_argument('--view-out', type=float, default=OUT,
                   help=f'm out from the gutter to look from (default {OUT:g})')
    p.add_argument('--view-above', type=float, default=ABOVE,
                   help=f'm above the lip to look from (default {ABOVE:g})')
    a = p.parse_args(remove_ros_args(args if args is not None else sys.argv)[1:])
    root = os.environ.get('WUKONG_ROOT', '.')
    gen = os.path.join(root, 'sim', 'generated', a.scenario)
    with open(os.path.join(gen, 'truth.json'), encoding='utf-8') as f:
        truth = json.load(f)
    world = os.path.join(gen, f'wukong_{a.scenario}.sdf')
    out_dir = a.out or os.path.join(root, 'log', 'sensor_check', time.strftime('%Y%m%d-%H%M%S'))
    os.makedirs(out_dir, exist_ok=True)
    try:
        skills, aim = plan_for(truth, a.view_out, a.view_above)
    except ValueError as e:
        print(f'[sensor_check] {e}', file=sys.stderr)
        return 2
    for i, s in enumerate(skills, 1):
        print(f'[sensor_check] {i:2d}. {describe(s)}')
    if a.poses:
        where = _start(a.poses)
        if where is None or math.hypot(*where) > START_TOLERANCE:
            print(f'[sensor_check] no takeoff: the drone stands at {where} (true north, east), '
                  f'not at the spawn point the truth is relative to; restart the simulation',
                  file=sys.stderr)
            return 2

    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    photos, scanned = {}, []
    try:
        def on_photo(label: str, path: str, pose) -> None:
            photos[label] = (path, tuple(pose), time.time())
        try:
            node = MissionNode(skills, MissionConfig(), Limits(), out_dir, on_photo,
                               name='sensor_check')
        except PlanRejected as e:
            print(f'[sensor_check] no takeoff: {e}', file=sys.stderr)
            return 2
        down = DepthCamera(node, node.pose_at, PX4_CLOCK, image_topic='/depth_down/image',
                           info_topic='/depth_down/camera_info', camera='down')

        def on_scan(label: str, pose, done) -> None:
            def finished(ok: bool) -> None:
                scanned.append(time.time())
                done(ok)
            down.capture(label, pose, finished)
        node.on_scan = on_scan
        flight_ok = spin_mission(node)
        node.destroy_node()
    finally:
        rclpy.try_shutdown()

    result = {'scenario': a.scenario, 'flight_ok': flight_ok, **aim}
    g = next(x for x in truth['gutters'] if x['name'] == aim['gutter'])
    true_at = None
    if a.poses:
        sys.path.insert(0, os.path.join(root, 'sim'))
        from evaluate import TruePoses
        true_at = TruePoses(a.poses).at
    sim_dir = os.path.join(root, 'sim')
    if down.clouds and scanned:
        pts, est = down.clouds[-1], down.poses[-1]
        np.savez_compressed(os.path.join(out_dir, 'down_points.npz'),
                            points=pts.astype(np.float32), pose=np.array(est))
        result['down'] = _distance_summary(surface_distance(pts, world, sim_dir))
        true = true_at(scanned[-1]) if true_at else None
        if true is not None:
            result['down']['pose_error'] = _pose_error(est, true)
            result['down']['from_true_pose'] = _distance_summary(
                surface_distance(repose(pts, est, true), world, sim_dir))
    if 'gimbal' in photos:
        path, pose, wall = photos['gimbal']
        result['gimbal'] = {'path': path, 'measured_pitch_deg': round(math.degrees(pose[6]), 1),
                            **draw_gutter(path, path.replace('.jpg', '_truth.jpg'), g,
                                          aim['debris'], pose)}
        true = true_at(wall) if true_at else None
        if true is not None:
            result['gimbal']['pose_error'] = _pose_error(pose, true)
            result['gimbal']['from_true_pose'] = draw_gutter(
                path, path.replace('.jpg', '_truth_true_pose.jpg'), g, aim['debris'],
                (*true[:4], 0.0, 0.0, pose[6], pose[7]))
        if a.judge:
            from . import llm
            from .judge import ModelJudge
            v = ModelJudge(llm.make_engine(a.engine)).judge(
                'Check this gutter and tell me if it needs cleaning', 'a roof gutter from above',
                QUESTION, path)
            result['gimbal']['judged'] = {'needs_attention': v.needs_attention,
                                          'confidence': v.confidence, 'findings': v.findings}
    if 'forward' in photos:
        result['forward_photo'] = photos['forward'][0]
    with open(os.path.join(out_dir, 'check.json'), 'w', encoding='utf-8') as f:
        json.dump(result, f, indent=2)
    print(json.dumps(result, indent=2))
    return 0 if flight_ok else 1


if __name__ == '__main__':
    sys.exit(main())
