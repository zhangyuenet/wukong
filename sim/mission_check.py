#!/usr/bin/env python3
# Copyright 2026 Yue Zhang
# SPDX-License-Identifier: Apache-2.0
"""
Run the M3 mission logic end to end without Gazebo: discovery, survey, inspection plan.

    python3 sim/mission_check.py two_storey row_end

Several scenes are checked at once, each in a process of its own (--jobs).
The real HouseTask code runs; the vehicle is ideal (it reaches every setpoint)
and depth scans are ray-cast from the generated world. Decide answers are
inserted exactly as Mission does: only if the rest of the plan passes
check_plan() from where the vehicle is. Then the eaves found and the photos
planned are compared with the ground truth.
不用 Gazebo 跑通 M3 的任务逻辑：发现、分层扫描、巡检规划。飞机按理想情况到达每个设定点，
深度图由光线投射生成；Decide 的结果与 Mission 一样，先通过检查才插入。
"""

import argparse
from concurrent.futures import ThreadPoolExecutor
import dataclasses
from dataclasses import dataclass, field
import json
import math
import os
import subprocess
import sys
import tempfile
import time
from typing import Callable, List, Optional, Sequence, Tuple

HERE = os.path.dirname(os.path.abspath(__file__))
# Scenes checked at once by default, and the memory one needs. On the development VM
# (six cores on a laptop with four fast ones) the 15 public scenes took 1598 s four at a
# time and 1964 s six at a time; a scene's process held 0.7 GB at most (2026-12-14).
JOBS = 4
SCENE_MEMORY_KB = 768 * 1024
sys.path.insert(0, HERE)


def depth_range_arg(argv: Sequence[str]) -> Optional[str]:
    """Return --depth-range from argv, in either form (`--depth-range 18.5`, `=18.5`), or None."""
    pre = argparse.ArgumentParser(add_help=False)
    pre.add_argument('--depth-range')
    return pre.parse_known_args(list(argv))[0].depth_range


# The depth range is read as the perception modules load: set it first, parsed
# as main() parses it (only `--depth-range 18.5` used to count; `=18.5` ran at
# the default). 有效深度距离在加载感知模块时读取，先按 main() 的规则解析并设置。
if depth_range_arg(sys.argv[1:]) is not None:
    os.environ['WUKONG_DEPTH_RANGE'] = depth_range_arg(sys.argv[1:])
# Left alone, OpenBLAS starts one thread per core, and here they only wait: on the
# six-core development VM a scene took 119 s with them (368% CPU) and 100 s with one
# (2026-12-14). Set before numpy loads; the processes of --jobs inherit it.
for _var in ('OPENBLAS_NUM_THREADS', 'OMP_NUM_THREADS', 'MKL_NUM_THREADS'):
    os.environ.setdefault(_var, '1')
import drop_check  # noqa: E402
import evaluate  # noqa: E402
import numpy as np  # noqa: E402
import outline_check  # noqa: E402
from perception_check import compare, K  # noqa: E402
import prior as site_prior  # noqa: E402
import raycast  # noqa: E402
from raycast import mesh_distance  # noqa: E402
import trees  # noqa: E402

from wukong_flight.skills import (check_plan, Decide, GoTo, leaves_lot, Limits,  # noqa: E402
                                  ReturnHome, Scan, Skill, Takeoff, TakePhoto)
from wukong_flight.way_down import Ask, Board  # noqa: E402
from wukong_mission.classify import TruthClassifier  # noqa: E402
from wukong_mission.explore import too_steep  # noqa: E402
from wukong_mission.gutter_task import crop_box, DOWN_LABEL, GutterRequest  # noqa: E402
from wukong_mission.house_task import (  # noqa: E402
    HouseTask, LOOK_AT, OVERVIEW, OVERVIEW_LEFT, OVERVIEW_RIGHT, TOP_VIEW)
from wukong_mission.inspection import EAVE_PIECES, OUTLINE_STRETCHES  # noqa: E402
from wukong_mission.judge import FakeJudge  # noqa: E402
from wukong_mission.keeper import Keeper  # noqa: E402
from wukong_mission.prior import load_prior  # noqa: E402
from wukong_mission.replay import Recorder  # noqa: E402
from wukong_mission.report import skipped_extra  # noqa: E402
from wukong_mission.world import load_world  # noqa: E402
from wukong_perception.depth_record import DepthRecord, FLIGHT, SCAN  # noqa: E402
from wukong_perception.geometry import (DEPTH_CAMERAS, DEPTH_RANGE, depth_rays,  # noqa: E402
                                        depth_to_points)


class RayCastDepth:
    """
    Stands in for DepthCamera: renders the generated world instead of reading ROS.

    down: class A+D's down-looking camera too, its scans and frames with the forward
    camera's, as GutterTask.attach() joins them. 也渲染 A+D 的下视相机，扫描和帧与前视
    相机的合在一起，和 GutterTask.attach() 一样。
    """

    def __init__(self, tris: np.ndarray, drift: float = 0.0, seed: int = 0,
                 heading_drift: float = 0.0, record: bool = False,
                 boxes: Optional[raycast.Boxes] = None, down: bool = False) -> None:
        self.tris = tris
        self.boxes = boxes             # trees, hit as boxes (raycast.load_boxes)
        self.cameras = ['forward', 'down'] if down else ['forward']
        self.clouds, self.labels, self.poses = [], [], []
        # Pose-estimate error, a random walk from scan to scan: the image is
        # rendered from the true pose, converted with the estimated one. drift
        # (m) is the position's, like GPS noise; heading_drift (deg) the
        # heading's, which in Gazebo is the larger: it starts that far off, as
        # PX4's did just after takeoff (-6 deg), then wanders within it.
        # 模拟位姿估计误差，逐次扫描随机游走：用真实位姿渲染，用带误差的位姿转换。drift
        # 是位置误差（米，类似 GPS 噪声）；heading_drift 是航向误差（度），Gazebo 中它是
        # 主要的：一开始就偏这么多（PX4 刚起飞时偏 -6 度），之后在这个范围内游走。
        self.drift = drift
        self.heading_drift = math.radians(heading_drift)
        self.rng = np.random.default_rng(seed)
        self.err = np.zeros(3)
        self.herr = -self.heading_drift
        # The frames the voxel map has not taken yet, in order: the scans and
        # frames along each leg, every flight_step metres (stride 8; 0 for
        # none), as DepthCamera takes them in flight; each (camera, ends, hit,
        # free). 体素地图还没取走的深度帧，按顺序：扫描，以及沿每段航线每隔 flight_step
        # 米取的一帧（为 0 时不取），和 DepthCamera 在飞行中一样；每帧为（相机, 终点,
        # 击中, 能否计为空）。Each with its number in the record (-1 when not
        # recording), as DepthCamera keeps them. 每帧连同它在记录中的编号（不记录时为 -1）。
        self._map: List[tuple] = []
        self.flight_step = 1.0
        # The depth behind every frame, to replay the decisions (record=True).
        # 每一帧背后的深度，用于重放决策。
        self.record: Optional[DepthRecord] = DepthRecord() if record else None

    def _keep(self, kind: str, label: str, depth: np.ndarray, stride: int,
              pose: Sequence[float], camera: str = 'forward') -> int:
        if self.record is None:
            return -1
        return self.record.add(kind, label, depth, stride, K, pose, True, camera)

    def _render(self, pose: Sequence[float], stride: int, camera: str) -> np.ndarray:
        offset, mount = DEPTH_CAMERAS[camera]
        return raycast.render_depth(self.tris, pose, stride=stride, boxes=self.boxes,
                                    offset_frd=offset, mount=mount)

    def _estimate(self, pose: Sequence[float]) -> Tuple[float, ...]:
        """Return the pose as the vehicle estimates it, with the errors of the moment."""
        return (pose[0] + self.err[0], pose[1] + self.err[1], pose[2] + self.err[2],
                pose[3] + self.herr) + tuple(pose[4:])

    def capture(self, label: str, pose: Sequence[float], done: Callable[[bool], None]) -> None:
        if self.drift:
            self.err = np.clip(self.err + self.rng.normal(0, self.drift / 3, 3),
                               -self.drift, self.drift)
            self.err[2] *= 0.5
        if self.heading_drift:
            self.herr = float(np.clip(self.herr + self.rng.normal(0, self.heading_drift / 3),
                                      -self.heading_drift, self.heading_drift))
        est = self._estimate(pose)
        for camera in self.cameras:
            offset, mount = DEPTH_CAMERAS[camera]
            depth = self._render(pose, 4, camera)
            self.clouds.append(depth_to_points(depth, K, est, offset, stride=4, mount=mount))
            # Ray ends as float32, as DepthCamera gives them. 射线终点用 float32，与
            # DepthCamera 一致。
            cam, ends, hit = depth_rays(depth, K, est, offset, stride=4, mount=mount)
            self.rays = getattr(self, 'rays', []) + [(cam, ends.astype(np.float32), hit)]
            name = label if camera == 'forward' else label + DOWN_LABEL
            self._map.append((self._keep(SCAN, name, depth, 4, est, camera),
                              (*self.rays[-1], True)))
            self.errors = getattr(self, 'errors', []) + [(*self.err, math.degrees(self.herr))]
            self.labels.append(name)
            # The pose it was converted with, as DepthCamera keeps it. 和 DepthCamera 一样，
            # 记下转换时用的位姿。
            self.poses.append(tuple(est) + (0.0,) * (6 - len(est)))
        done(True)

    def in_flight(self, a: Sequence[float], b: Sequence[float], heading: float) -> None:
        """Add the frames taken along the leg a -> b, every flight_step metres, for the map."""
        if self.flight_step <= 0:
            return
        n = int(math.dist(a, b) // self.flight_step)
        for k in range(1, n + 1):
            p = [a[i] + (b[i] - a[i]) * k * self.flight_step / math.dist(a, b) for i in range(3)]
            est = self._estimate((*p, heading))
            for camera in self.cameras:
                offset, mount = DEPTH_CAMERAS[camera]
                depth = self._render((*p, heading), 8, camera)
                cam, ends, hit = depth_rays(depth, K, est, offset, stride=8, mount=mount)
                self._map.append((self._keep(FLIGHT, '', depth, 8, est, camera),
                                  (cam, ends.astype(np.float32), hit, True)))

    def take_frames(self) -> List[tuple]:
        """Return the frames for the voxel map since the last call, as DepthCamera does."""
        out, self._map = self._map, []
        if self.record is not None:
            self.record.took([n for n, _ in out])
        return [frame for _, frame in out]


class TruthMarker(TruthClassifier):
    """
    Marks the target from above too, as a faultless model would (outline_check).

    taken_at: where the next photo is really taken (fly sets it); the task places the
    answer by the pose the vehicle believes, so a pose error shows as it does in flight.
    """

    def __init__(self, truth: dict, scene: str) -> None:
        super().__init__(truth)
        self.roofs = outline_check.load_truth(scene)
        self.taken_at: Optional[tuple] = None

    def mark_target(self, photo: tuple, out: str, ground: float, hfov_deg: float,
                    site: Optional[str] = None) -> dict:
        return outline_check.perfect_answer(self.roofs, self.taken_at or photo[1])


CLEARANCE = 1.0   # m: closer than this to a real building counts as a collision


def _near_tree(a, b, trees_, column: Optional[Tuple[float, float]] = None):
    """
    Where the leg a -> b comes within the tree margin of a branch or under a crown, or None.

    column: the open column the operator confirms clear above the takeoff point (0, 0),
    (radius, the drone's body, evaluate.COLUMN_BODY): where the body is wholly inside it,
    only the branches reaching into the column count (evaluate.branch_distance).
    """
    n = max(1, int(math.dist(a, b) / 0.25))
    k = np.linspace(0.0, 1.0, n + 1)[:, None]
    ned = np.array(a) + k * (np.array(b) - np.array(a))       # (north, east, altitude)
    enu = ned[:, [1, 0, 2]]
    for name, boxes, (tn, te, radius, top) in trees_:
        d = evaluate.branch_distance(enu, boxes, column)
        i = int(np.argmin(d))
        if d[i] < trees.TREE_MARGIN:
            return name, tuple(ned[i]), f'{d[i]:.1f} m from a branch'
        under = (np.hypot(ned[:, 0] - tn, ned[:, 1] - te) < radius) & (ned[:, 2] < top)
        if under.any():
            return name, tuple(ned[int(np.argmax(under))]), 'under the crown'
    return None


def _too_close(a, b, tris):
    """Where the leg a -> b comes within CLEARANCE of the real world, or None."""
    if tris is None or len(tris) == 0:
        return None
    n = max(1, int(math.dist(a, b) / 0.25))
    k = np.linspace(0.0, 1.0, n + 1)[:, None]
    ned = np.array(a) + k * (np.array(b) - np.array(a))       # (north, east, altitude)
    enu = ned[:, [1, 0, 2]]
    d = mesh_distance(enu, tris)
    i = int(np.argmin(d))
    return (tuple(ned[i]), float(d[i])) if d[i] < CLEARANCE else None


# The least share of the positions with a way down, and of the lists that are whole (AC9 of
# docs/designs/sudden-battery-drop.md), on the scenes the design set them for.
WAYS_AT_LEAST = {'basic': (0.85, 0.95), 'tree_corner': (0.85, 0.95)}


class WaysDown:
    """
    The keeper, asked along the flight as in the air, and its ways held to the scene's truth.

    Where a decision is taken, before it, and at the middle of each leg of 2 m or more, on
    what the map holds as the leg begins.
    """

    def __init__(self, task: HouseTask, scene: 'drop_check.Scene') -> None:
        """Make a keeper of the task's map."""
        self.board, self.scene = Board(), scene
        self.keeper = Keeper(task, self.board)
        self.asked = self.whole = self.found = self.given = self.off = self.below = 0
        self.longest = 0.0
        self.none: List[tuple] = []
        self.problems: List[str] = []

    def at(self, p: Tuple[float, float, float]) -> None:
        """Ask for the ways down from p, and check each."""
        done = self.keeper.one_round(Ask(0.0, tuple(float(v) for v in p)))
        if done is None:                             # no map yet
            return
        ways = self.board.ways
        self.asked += 1
        self.whole += ways.complete
        self.found += bool(ways.ways)
        self.longest = max(self.longest, done.work)
        if not ways.ways:
            self.none.append((tuple(round(v, 1) for v in p), ways.complete))
        for w in ways.ways:
            self.given += 1
            self.off += w.off_lot
            self.below += not w.legs
            for why in drop_check.way_on_truth(self.scene, w.start, w.legs):
                self.problems.append(f'a way down from N {p[0]:.1f} E {p[1]:.1f} alt {p[2]:.1f} '
                                     f'to N {w.place[0]:.1f} E {w.place[1]:.1f}: {why}')

    def say(self, name: str, verbose: bool) -> bool:
        """Print the shares and what is wrong; return whether all is as it must be."""
        if not self.asked:
            print('   ways down: never asked')
            return False
        found, whole = self.found / self.asked, self.whole / self.asked
        print(f'   ways down: a way at {self.found} of {self.asked} positions ({found:.0%}), '
              f'the list whole at {whole:.0%}, {1000 * self.longest:.0f} ms at most; '
              f'{self.given} ways held to the truth ({self.below} right below, {self.off} off '
              f'the lot), {len(self.problems)} problem(s)')
        if verbose:
            for p, all_tried in self.none:
                print(f'   no way down from {p}' + ('' if all_tried else ' (not all tried)'))
        for p in self.problems[:20]:
            print('   PROBLEM', p)
        least = WAYS_AT_LEAST.get(name, (0.0, 0.0))
        if found < least[0] or whole < least[1]:
            print(f'   PROBLEM too few ways down (at least {least[0]:.0%}, whole {least[1]:.0%})')
            return False
        return not self.problems


@dataclass
class Flight:
    """What an ideal vehicle did with a plan."""

    photos: List[str] = field(default_factory=list)
    above: int = 0                   # of them from above, with the gimbal camera
    problems: List[str] = field(default_factory=list)
    scans: int = 0
    flown: float = 0.0               # m
    # Legs climbing or descending more steeply than the vehicle's class allows
    # (HouseTask._steep_ok): (from, to). 比这一类飞机允许的更陡的升降段。
    steep: List[tuple] = field(default_factory=list)


def fly(task: HouseTask, plan: List[Skill], start: Tuple[float, float], limits: Limits,
        tris: Optional[np.ndarray] = None, trees_: Sequence[tuple] = (),
        lot: Sequence[Tuple[float, float]] = (), ways: Optional[WaysDown] = None) -> Flight:
    """
    Execute a plan with an ideal vehicle.

    trees_: (name, boxes, envelope) per tree: a leg nearer than the tree margin
    to a branch, or under a crown, is a problem. 每棵树：离枝条不到树木余量、或进入
    树冠下方的航段都算问题。lot: the owner's lot (truth): a leg off it is a problem.
    业主的地块：离开它的航段是问题。ways: asked for the ways down along the flight.
    """
    pos = (start[0], start[1], 0.0)
    trail = []                      # the points flown through, as Mission keeps them (.flown)
    heading = task.facing
    out = Flight()
    photos, problems = out.photos, out.problems
    i = 0
    while i < len(plan):
        s = plan[i]
        if isinstance(s, Takeoff):
            pos = (start[0], start[1], s.altitude)
            trail.append(pos)
        elif isinstance(s, GoTo):
            new = (s.north, s.east, s.altitude)
            hit = _too_close(pos, new, tris)
            if hit:
                (n, e, z), d = hit
                problems.append(f'skill {i + 1}: leg to N {new[0]:.1f} E {new[1]:.1f} alt '
                                f'{new[2]:.1f} passes {d:.1f} m from the house at '
                                f'N {n:.1f} E {e:.1f} alt {z:.1f}')
            off = leaves_lot(pos, new, lot, 0.25)
            if off is not None:
                problems.append(f'skill {i + 1}: leg to N {new[0]:.1f} E {new[1]:.1f} alt '
                                f'{new[2]:.1f} leaves the lot at N {off[0]:.1f} E {off[1]:.1f}')
            near = _near_tree(pos, new, trees_, (limits.column_radius, evaluate.COLUMN_BODY)
                              if limits.column_radius > 0.0 else None)
            if near:
                name, (n, e, z), what = near
                problems.append(f'skill {i + 1}: leg to N {new[0]:.1f} E {new[1]:.1f} alt '
                                f'{new[2]:.1f} comes {what} of {name} at N {n:.1f} '
                                f'E {e:.1f} alt {z:.1f} (margin {trees.TREE_MARGIN:g} m)')
            if too_steep(pos, new, task.explore.max_slope_deg) and not task._steep_ok(pos, new):
                out.steep.append((tuple(round(v, 1) for v in pos),
                                  tuple(round(v, 1) for v in new)))
            # The drone turns towards look_at as the leg starts (Mission).
            # 飞机在这一段开始时转向 look_at。
            if s.look_at is not None:
                heading = math.atan2(s.look_at[1] - s.east, s.look_at[0] - s.north)
            if ways is not None and math.dist(pos, new) >= 2.0:
                ways.at(tuple((a + b) / 2 for a, b in zip(pos, new)))
            task.depth.in_flight(pos, new, heading)
            out.flown += math.dist(pos, new)
            pos = new
            trail.append(pos)
        elif isinstance(s, Scan):
            task.depth.capture(s.label, (*pos, heading), lambda ok: None)
            out.scans += 1
        elif isinstance(s, TakePhoto):
            if s.label in (OVERVIEW, OVERVIEW_LEFT, OVERVIEW_RIGHT):
                task.on_photo(s.label, '', (*pos, heading, 0.0, 0.0))
            elif s.label.startswith(LOOK_AT):
                # To ask what was measured there (HouseTask._look): TruthClassifier
                # answers from the scenario, not from the photo.
                pitch = math.radians(s.gimbal_pitch or 0.0)
                task.on_photo(s.label, '', (*pos, heading, 0.0, 0.0, pitch, 0.0))
            elif s.label.startswith(TOP_VIEW):
                true = (*pos, heading, 0.0, 0.0, math.radians(s.gimbal_pitch or 0.0), 0.0)
                task.classifier.taken_at = true
                task.on_photo(s.label, '', task.depth._estimate(true))
            else:
                photos.append(s.label)
                target = task.targets.get(s.label)
                if s.gimbal_pitch is not None and target is not None:
                    # From above: the segment must be in the picture at the planned
                    # pose and pitch. 从上方拍：按计划的位姿和俯仰角，水槽段须在画面里。
                    out.above += 1
                    pose = (*pos, heading, 0.0, 0.0, math.radians(s.gimbal_pitch), 0.0)
                    if crop_box(target, pose) is None:
                        problems.append(f'photo {s.label} from above at {s.gimbal_pitch:.0f} deg: '
                                        'the segment is not in the picture')
        elif isinstance(s, Decide):
            if ways is not None:
                ways.at(pos)
            t0 = time.time()
            skills, new_limits, note = task.on_decide(s.label, (*pos, heading))
            dt = time.time() - t0
            print(f'   decide "{s.label}" ({dt:.1f}s): {note}')
            if skills:
                lim = new_limits or limits
                # Same rule as Mission: skills that end the mission replace the rest.
                terminal = isinstance(skills[-1], (ReturnHome,))
                rest = list(skills) if terminal else list(skills) + plan[i + 1:]
                check = check_plan(rest, lim, start, initial=pos, flown=trail)
                if check.ok:
                    plan = plan[:i + 1] + rest
                    limits = lim
                else:
                    problems += [f'decide {s.label} rejected: {e}' for e in check.errors[:3]]
                    # Same rule as Mission: with new limits, the rest of the old
                    # plan must pass on them too, or the vehicle holds for the
                    # pilot, then goes back the way it came.
                    # 与 Mission 相同：旧计划剩下的部分也要按新约束通过。
                    old = plan[i + 1:]
                    if new_limits is not None and old:
                        if not check_plan(old, lim, start, initial=pos, flown=trail).ok:
                            problems.append(f'decide {s.label}: the rest of the plan fails on '
                                            'the latest map too: holding for the pilot')
                            break
                        limits = lim
        elif isinstance(s, ReturnHome):
            break
        i += 1
    return out


def planned_report(task: HouseTask) -> dict:
    """
    Return the planned photos as a report: each claims what the plan says is the target's.

    For a townhouse unit that is the part between the party walls as read (the
    photos run on past them so the boundary shows; that part counts only if a
    photo shows the boundary there, which needs the real judge). Scored with
    sim/evaluate.py's rules for gaps and intrusion; the answers mean nothing.
    把计划拍摄的照片当成报告：每段只声明计划认定属于目标户的部分，按 evaluate.py 的
    漏拍和越界规则检查（判断结果无意义）。
    """
    photos = []
    for t in task.targets.values():
        a, b = t.claim if t.claim is not None else (t.start, t.end)
        if math.dist(a, b) < 0.05:
            continue                     # wholly past a party wall: the neighbour's
        photos.append({'needs_attention': 'no', 'findings': '',
                       'extra': {'gutter': t.gutter, 'segment': t.segment,
                                 'from': list(a), 'to': list(b),
                                 'height': t.height - task_ground(task)}})
    # Segments set aside, with the reason, as run_task reports them.
    # 放弃的段及原因，和 run_task 的报告一样。
    for sk in getattr(task, 'skipped', []):
        if sk.segment:
            photos.append({'needs_attention': 'skipped', 'findings': f'not inspected: {sk.reason}',
                           'extra': skipped_extra(sk, task_ground(task))})
    return {'flight_ok': True, 'photos': photos}


def task_ground(task: HouseTask) -> float:
    return getattr(task, '_ground', 0.0)


def check(name: str, verbose: bool = False, drift: float = 0.0, register: bool = True,
          classify: bool = True, fly_unseen: bool = False, heading_drift: float = 0.0,
          steep_seen_free: bool = False, record: Optional[str] = None,
          gimbal: bool = True, prior: Optional[dict] = None,
          ceiling: Optional[float] = None) -> bool:
    gen = os.path.join(HERE, 'generated', name)
    truth = json.load(open(os.path.join(gen, 'truth.json')))
    world = load_world(os.path.join(gen, 'map.yaml'))
    if ceiling is not None:
        world = dataclasses.replace(world, limits=dataclasses.replace(
            world.limits, max_altitude=ceiling))
    tris = raycast.load_triangles(os.path.join(gen, f'wukong_{name}.sdf'))
    out = tempfile.mkdtemp(prefix=f'mission_{name}_')
    if prior is not None:
        # A site prior made here with these errors, in place of the scene's own.
        spec: dict = {}
        site_prior.write(out, os.path.join(gen, f'wukong_{name}.sdf'), truth, spec, prior)
        world = dataclasses.replace(world, prior=load_prior(spec['prior'], out))
    start = (0.0, 0.0)
    # An M2 map names its house (a rough position); an M3 map none.
    # M2 的地图给出房屋名和大概位置；M3 的地图不给。
    house = world.rough_houses[0].name if world.rough_houses else 'nearest'
    task = HouseTask(world, GutterRequest('all gutters', house, []), start, out,
                     FakeJudge(), 'check all gutters', log=lambda m: print('  ', m),
                     facing=math.radians(truth.get('takeoff_facing_deg', 0.0)))
    world_sdf = os.path.join(gen, f'wukong_{name}.sdf')
    # Sensor class A+D by default, as scripts/sim.sh flies: the gimbal camera and the
    # down-looking depth camera. 默认是 A+D 类，和 sim.sh 一样：云台相机和下视深度相机。
    task.gimbal = task.down_camera = gimbal
    task.depth = RayCastDepth(tris, drift, heading_drift=heading_drift,
                              record=record is not None, boxes=raycast.load_boxes(world_sdf),
                              down=gimbal)
    trees_ = [(o['name'], raycast.boxes_from(o['boxes']), trees.envelope(o))
              for o in truth.get('obstacles', [])]
    if classify:
        task.classifier = TruthMarker(truth, name)
    task.register = register
    if fly_unseen:
        # As M3 did: space not seen counts as free outside the house.
        # 按 M3 的方式：房屋以外没看到的空间算作空。
        task.survey = dataclasses.replace(task.survey, seen_free_only=False)
    if steep_seen_free:
        # Only to measure what the slope rule costs. 只用于测量坡度规则的代价。
        task.explore = dataclasses.replace(task.explore, steep_seen_free=True)
    recorder = Recorder(task, os.path.join(gen, 'map.yaml')) if record is not None else None
    print(f'== {name} (depth range {DEPTH_RANGE:g} m)')
    if world.prior is not None:
        print(f'   site prior: {world.prior.describe()} (errors put in: '
              f'{json.dumps(truth.get("prior", {}))})')
    why = task.before_takeoff()
    if why:
        # Right only where the scene says so: snow lies on it.
        good = bool(truth.get('prior', {}).get('snow'))
        print(f'   no takeoff: {why}\n   ' + ('OK' if good else 'NOT OK'))
        return good
    plan = task.plan()
    t0 = time.time()
    solid = raycast.load_triangles(os.path.join(gen, f'wukong_{name}.sdf'), skip_debris=True)
    ways = WaysDown(task, drop_check.Scene(truth, world_sdf))
    flight = fly(task, plan, start, task.world.limits, solid, trees_,
                 [tuple(p) for p in truth.get('lot', [])], ways)
    photos, problems = flight.photos, flight.problems
    if recorder is not None:
        where = os.path.join(record, name)
        os.makedirs(where, exist_ok=True)
        print(f'   recorded for replay in {where}: {recorder.save(where)}')
    eaves_json = os.path.join(out, 'eaves.json')
    task._ground = json.load(open(eaves_json))['ground_level'] if os.path.exists(eaves_json) else 0
    # Stretches of edge not measured, not segments of an eave.
    pieces = sum(1 for sk in task.skipped if sk.gutter in (EAVE_PIECES, OUTLINE_STRETCHES))
    print(f'   {flight.scans} scans ({task.way_checks} way checks), {len(photos)} photos '
          f'planned ({flight.above} from above), {len(task.skipped) - pieces} skipped, '
          + (f'{pieces} stretch(es) of edge not measured, ' if pieces else '')
          + f'{flight.flown:.0f} m flown, '
          f'{len(flight.steep)} leg(s) steeper than {task.explore.max_slope_deg:.1f} deg '
          f'where not allowed, '
          f'{time.time() - t0:.0f}s')
    if verbose:
        for a, b in flight.steep:
            print(f'   steep: {a} -> {b}')
    for p in problems:
        print('   PROBLEM', p)
    good_ways = ways.say(name, verbose)
    target = [g for g in truth['gutters'] if g.get('target', True)]
    rows, extra = compare(task.eaves, target)
    missed = [r for r in rows if r[1] == 'MISSED']
    good = not problems and not missed and good_ways
    if getattr(task, 'refusal', None):
        print(f'   not inspected: {task.refusal}')
    if task.placement is not None:
        print(f'   site prior placed {task.placement.describe()}')
    if truth.get('prior', {}).get('snow'):
        print('   took off with snow on the site')
        good = False
    _, scored, _ = evaluate.evaluate(planned_report(task), truth, gimbal=gimbal)
    for p in scored:
        print('  ', p)
        good = False
    for r in missed:
        print('   MISSED eave', r[0])
    for e in extra:
        print(f'   EXTRA eave {e.name}: {e.start} -> {e.end} at {e.height:.2f} m')
        good = False
    print('   ' + ('OK' if good else 'NOT OK'))
    return good


def default_jobs() -> int:
    """Return how many scenes to check at once: JOBS, fewer if cores or free memory are."""
    cores = len(os.sched_getaffinity(0)) if hasattr(os, 'sched_getaffinity') else os.cpu_count()
    jobs = min(JOBS, cores or 1)
    try:
        with open('/proc/meminfo') as f:
            free = next(int(line.split()[1]) for line in f if line.startswith('MemAvailable:'))
    except (OSError, StopIteration, ValueError):
        return jobs
    return max(1, min(jobs, free // SCENE_MEMORY_KB))


def child_flags(ap: argparse.ArgumentParser, args: argparse.Namespace) -> List[str]:
    """Return the options in args that are not at their defaults, but --jobs."""
    out: List[str] = []
    for a in ap._actions:
        value = getattr(args, a.dest, None)
        if not a.option_strings or a.dest in ('help', 'jobs') or value == a.default:
            continue
        out += [a.option_strings[-1]] + ([] if a.nargs == 0 else [str(value)])
    return out


def check_apart(names: Sequence[str], flags: Sequence[str], jobs: int) -> List[bool]:
    """
    Check each scene in a process of its own, jobs of them at a time.

    A scene's output is printed whole, in the order given, as soon as it and the
    scenes before it are done.
    """
    def one(name: str) -> Tuple[bool, str, float]:
        t0 = time.time()
        r = subprocess.run([sys.executable, os.path.abspath(__file__), *flags, '--jobs', '1',
                            name], stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
        return r.returncode == 0, r.stdout, time.time() - t0

    results = []
    with ThreadPoolExecutor(jobs) as pool:
        for name, done in zip(names, [pool.submit(one, n) for n in names]):
            good, text, took = done.result()
            print(text + f'   ({name}: {took:.0f} s in its own process)', flush=True)
            results.append(good)
    return results


def main(argv: Optional[List[str]] = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    ap.add_argument('scenarios', nargs='+')
    ap.add_argument('-j', '--jobs', type=int, default=default_jobs(),
                    help=f'scenes checked at once, each in a process of its own (default '
                         f'{JOBS}, fewer if cores or free memory are fewer; 1 checks them one '
                         f'after another in this process)')
    ap.add_argument('-v', '--verbose', action='store_true')
    ap.add_argument('--drift', type=float, default=0.0,
                    help='position-estimate error in m (random walk, like GPS noise)')
    ap.add_argument('--heading-drift', type=float, default=0.0,
                    help='heading-estimate error in degrees (starts that far off, then a '
                         'random walk within it, as in Gazebo)')
    ap.add_argument('--no-register', action='store_true',
                    help='do not line the survey scans up before measuring the eaves')
    ap.add_argument('--depth-range', type=float,
                    help='effective depth range in m (default 10; 18.5 before 2026-11-30)')
    ap.add_argument('--fly-unseen', action='store_true',
                    help='plan as M3 did, space not seen counting as free outside the house '
                         '(by default only through space seen free, M4 class A)')
    ap.add_argument('--steep-seen-free', action='store_true',
                    help='climb and descend steeply, even straight up or down, where the '
                         'voxel map has the way seen free already (class A keeps to 20 deg '
                         'outside the open column; this only measures what that costs)')
    ap.add_argument('--no-classify', action='store_true',
                    help='skip the house-type judgement (the drone must then refuse to inspect)')
    ap.add_argument('--class-a', action='store_true',
                    help='no gimbal camera, no down-looking depth camera: photograph from the '
                         'side only, change altitude as class A (sensor class A)')
    ap.add_argument('--prior', metavar='JSON',
                    help='fly with a site prior made from the scene with these errors, in '
                         'place of its own: the keys of sim/prior.py as JSON, e.g. {} or '
                         '{"offset": [1, -1]}')
    ap.add_argument('--ceiling', type=float, metavar='M',
                    help="the highest altitude allowed, in place of the map's: from 30 the "
                         'target is marked from above first, which the maps of 18 m do not '
                         'allow')
    ap.add_argument('--record', metavar='DIR',
                    help="record every decision's inputs in DIR/<scenario> for "
                         'sim/decision_replay.py, as run_task does in flight')
    args = ap.parse_args(argv)
    t0 = time.time()
    if args.jobs > 1 and len(args.scenarios) > 1:
        results = check_apart(args.scenarios, child_flags(ap, args),
                              min(args.jobs, len(args.scenarios)))
        print(f'{sum(results)} of {len(results)} OK in {time.time() - t0:.0f} s, '
              f'{min(args.jobs, len(args.scenarios))} at a time')
        return 0 if all(results) else 1
    # Every scenario is checked, also after one fails. 一个场景失败后其余的照样检查。
    results = [check(n, args.verbose, args.drift, not args.no_register, not args.no_classify,
                     args.fly_unseen, args.heading_drift, args.steep_seen_free, args.record,
                     not args.class_a, json.loads(args.prior) if args.prior else None,
                     args.ceiling)
               for n in args.scenarios]
    return 0 if all(results) else 1


if __name__ == '__main__':
    sys.exit(main())
