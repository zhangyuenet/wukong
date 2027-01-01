# Copyright 2026 Yue Zhang
# SPDX-License-Identifier: Apache-2.0
"""
A ROS 2 node that flies one checked plan, and the loop that runs it.

Used by `fly_mission` (waypoints from parameters) and by wukong_mission's
`run_task` (a plan written by a large model).
fly_mission 和 wukong_mission 的 run_task 都用它来执行计划。

Ctrl+C during flight brakes and lands; a second Ctrl+C exits at once
(PX4 then handles the loss of offboard setpoints with its own failsafe).
飞行中按 Ctrl+C 会先刹车再降落；再按一次立即退出，由 PX4 的失效保护接管。
"""

import gc
import math
import os
import re
import sys
import threading
import time
import traceback
from typing import Callable, Optional, Sequence, Tuple, Union

import rclpy
from rclpy.node import Node

from .flight_trace import FlightTrace, TickClock
from .mission import FLYING_PHASES, Mission, MissionConfig, Phase, VehicleState
from .px4_link import Px4Link
from .skills import Decide, Limits, Skill, TakePhoto

# Vehicle pose when a scan or decision is requested: (north, east, altitude, heading,
# roll, pitch), in plan coordinates; angles in radians, heading 0 north, pi/2 east.
Pose = Tuple[float, float, float, float, float, float]
# (label, pose, done): capture a depth frame, then call done(ok). Must not block.
ScanCallback = Callable[[str, Pose, Callable[[bool], None]], None]
# (label, pose) -> (skills or None, new limits or None, note). Runs in a worker
# thread, so it may take seconds (perception); the vehicle holds position meanwhile.
DecideCallback = Callable[[str, Pose], Tuple[Optional[list], Optional[Limits], str]]
# (label, path, pose when the photo was requested). A gimbal photo's pose has the
# gimbal's measured pitch and roll appended (radians; geometry.gimbal_view).
# 云台照片的位姿后面追加云台实测的俯仰和横滚。
PhotoCallback = Callable[[str, str, Pose], None]


# A tick slower than this, or a gap between ticks longer, is logged with what took the
# time; so is a garbage collection longer than SLOW_GC. PX4 leaves offboard mode after
# COM_OF_LOSS_T (1 s) without a setpoint: in Gazebo (close_neighbours) the ticks stopped
# for 13.7 s right after a decision, and nothing said why. 比这更慢的一次 tick、或两次
# tick 之间更长的间隔，连同耗时的部分一起记下；超过 SLOW_GC 的垃圾回收也记下。PX4 在
# 1 秒收不到设定点后退出 offboard：Gazebo 中 tick 曾在一次决策之后停了 13.7 秒，原因不明。
SLOW_TICK = 0.3     # s
SLOW_GC = 0.2       # s


def _slug(text: str) -> str:
    return re.sub(r'[^A-Za-z0-9_-]+', '_', text).strip('_')[:40] or 'photo'


class MissionNode(Node):

    def __init__(self, plan: Sequence[Skill], config: MissionConfig = MissionConfig(),
                 limits: Limits = Limits(), output_dir: str = '.',
                 on_photo: Optional[PhotoCallback] = None, name: str = 'mission',
                 rate_hz: float = 20.0, frame: str = 'takeoff',
                 start: Optional[Tuple[float, float]] = None,
                 on_scan: Optional[ScanCallback] = None,
                 on_decide: Optional[DecideCallback] = None,
                 trace: Optional[str] = None) -> None:
        """
        Make the node that flies plan; PlanRejected if it may not fly.

        trace: the file the flight is recorded in for its scorer (flight_trace.py), from
        the start of the flight to its end; None: not recorded.
        """
        super().__init__(name)
        # Raises PlanRejected before anything is sent to PX4.
        self.mission = Mission(plan, config, limits, frame, start)
        self.link = Px4Link(self)
        self.output_dir = output_dir
        self.on_photo = on_photo
        self.on_scan = on_scan
        self.on_decide = on_decide
        self._decide_thread: Optional[threading.Thread] = None
        self.camera = None
        self.gimbal_camera = None      # made when the gimbal is first turned
        self._photo: Optional[str] = None   # label of the photo a camera is taking
        # A Decide skill may add photos later, so have the camera ready.
        if any(isinstance(s, (TakePhoto, Decide)) for s in plan):
            from .camera import Camera   # Pillow only needed when taking photos
            self.camera = Camera(self)
        self._last_report = 0.0
        self._had_contact = False
        self._tick_end: Optional[float] = None
        self._trace_path = trace
        self.trace: Optional[FlightTrace] = None     # made as the flight starts
        self._ticks = TickClock()
        self._battery_at = -math.inf                 # the last charge recorded in it
        self._gc_slow: list = []           # (generation, seconds), logged at the next tick
        self._gc_start = 0.0
        gc.callbacks.append(self._on_gc)
        self.create_timer(1.0 / rate_hz, self._tick)

    def _on_gc(self, phase: str, info: dict) -> None:
        """Note garbage collections that take more than SLOW_GC (logged by the next tick)."""
        if phase == 'start':
            self._gc_start = time.monotonic()
        elif time.monotonic() - self._gc_start > SLOW_GC:
            self._gc_slow.append((info.get('generation'), time.monotonic() - self._gc_start))

    def destroy_node(self) -> None:
        if self._on_gc in gc.callbacks:
            gc.callbacks.remove(self._on_gc)
        super().destroy_node()

    def _tick(self) -> None:
        if self.mission.finished:
            return
        t0 = time.monotonic()
        if self._tick_end is not None and t0 - self._tick_end > SLOW_TICK:
            self.get_logger().warn(f'no tick for {t0 - self._tick_end:.1f} s')
        while self._gc_slow:
            gen, took = self._gc_slow.pop(0)
            self.get_logger().warn(f'garbage collection (generation {gen}) took {took:.1f} s')
        try:
            self._tick_body(t0)
        finally:
            self._tick_end = time.monotonic()

    def _tick_body(self, t0: float) -> None:
        self._tidy_cameras()
        state = self.link.state()
        if self._had_contact and not (state.connected and state.position_valid):
            # Say which messages stopped, to find out why. 记录哪些消息停了，便于查原因。
            self.get_logger().warn(f'no fresh vehicle state: {self.link.describe_ages()}')
        self._had_contact = state.connected and state.position_valid
        t1 = time.monotonic()
        out = self.mission.step(state)
        self._ticks.stepped(t1)
        t2 = time.monotonic()
        if out.setpoint is not None:
            self.link.send_setpoint(out.setpoint)
        self._ticks.tick(out.setpoint is not None)
        self._record(state, out)
        for event in out.events:
            # rclpy pins each logging call site to one severity, so use two call sites.
            if self.mission.phase == Phase.ABORTED:
                self.get_logger().error(event)
            else:
                self.get_logger().info(event)
        for command in out.commands:
            self.get_logger().info(f'command: {command.value}')
            self.link.send_command(command)
        if out.photo_soon is not None:
            cam = self._gimbal_camera() if out.photo_soon else self.camera
            if cam is not None:
                cam.warm()
        if out.gimbal is not None:
            self._point_gimbal(out.gimbal)
        if out.photo is not None:
            self._take_photo(out.photo, state, out.photo_gimbal, out.photo_attitude)
        if out.scan is not None:
            self._scan(out.scan, state)
        if out.decide is not None:
            self._decide(out.decide, state)
        t3 = time.monotonic()
        if t3 - t0 > SLOW_TICK:
            self.get_logger().warn(f'slow tick, {t3 - t0:.1f} s: cameras {t1 - t0:.1f} s, '
                                   f'mission {t2 - t1:.1f} s, the rest {t3 - t2:.1f} s')

        if state.t - self._last_report >= 2.0 and state.connected:
            self._last_report = state.t
            self.get_logger().info(
                f'[{self.mission.phase.value}] '
                f'pos N={state.x:.1f} E={state.y:.1f} alt={-state.z:.1f} '
                f'speed={state.speed:.1f} armed={state.armed} offboard={state.offboard}'
                + ('' if math.isnan(state.battery) else f' battery={100 * state.battery:.0f}%'))

    def note(self, kind: str, **fields: object) -> None:
        """Add a record to the flight's trace, if one is kept and has begun; from any thread."""
        if self.trace is not None:
            self.trace.add(kind, **fields)

    def _record(self, state, out) -> None:
        """Add the tick to the flight's trace: from the first tick flying to the last."""
        m = self.mission
        if self.trace is None:
            if self._trace_path is None or m.phase not in FLYING_PHASES:
                return
            self.trace = FlightTrace(self._trace_path)
            self.trace.add('start', t=state.t)
        add = self.trace.add
        if not math.isnan(state.battery) and state.battery_t > self._battery_at:
            self._battery_at = state.battery_t
            add('battery', t=state.t, at=state.battery_t, charge=state.battery,
                phase=m.phase.value, armed=state.armed)
        add('tick', t=state.t, gap=self._ticks.gap, step=self._ticks.step, phase=m.phase.value,
            sent=out.setpoint is not None)
        for command in out.commands:
            add('command', t=state.t, what=command.value)
        for kind, fields in out.records:
            add(kind, t=state.t, **fields)
        for event in out.events:
            add('event', t=state.t, what=event)
        if m.finished:
            add('end', t=state.t, phase=m.phase.value, failure=m.failure)

    def _pose(self, state) -> Pose:
        return (*self.mission.plan_position(state), state.heading, state.roll, state.pitch)

    def pose_at(self, stamp_us: float, clock: str) -> Union[Pose, str]:
        """
        Return the pose in plan coordinates at a camera frame's stamp (us, on clock), or why not.

        clock: pose_history.PX4_CLOCK or COMPANION_CLOCK. Not before takeoff
        (no home yet), nor when the moment cannot be told well (see
        Px4Link.pose_at). 起飞前（还没有起点）或成像时刻的位姿无法确定时，返回原因。
        """
        if not self.mission.has_home:
            return 'before takeoff'
        p = self.link.pose_at(stamp_us, clock)
        if isinstance(p, str):
            return p
        x, y, z, heading, roll, pitch = p
        s = VehicleState(t=0.0, connected=True, position_valid=True, x=x, y=y, z=z)
        return (*self.mission.plan_position(s), heading, roll, pitch)

    def _scan(self, label: str, state) -> None:
        if self.on_scan is None:
            self.mission.scan_done(False)
            return

        def done(ok: bool) -> None:
            # A scan that ends after its time answers nothing: the mission has gone on,
            # and what waits now is another skill. In Gazebo (the owner's scene,
            # 2026-12-09) a way check timed out, and its answer, 0.1 s later, was taken
            # by the decision next for its own: the node failed. What the scan saw is
            # kept all the same. 超时后才结束的扫描不再作答：任务已经往下走，现在等待的是
            # 别的技能。Gazebo 中一次查看航线的扫描超时，0.1 秒后它的回答被下一个决策当成
            # 自己的，节点因此出错。扫描看到的东西照样保留。
            if not self.mission.scan_pending(label):
                self.get_logger().warn(f'scan "{label}" ended after its time: not an answer')
                return
            self.mission.scan_done(ok)

        self.on_scan(label, self._pose(state), done)

    def _decide(self, label: str, state) -> None:
        if self.on_decide is None:
            self.mission.decide_done(None, why='no decision maker')
            return
        # Plan from the hold point: the check starts there. 从目标点开始规划，检查也从那里开始。
        pose = (*self.mission.hold_position(state), state.heading, state.roll, state.pitch)

        def work() -> None:
            # Time and processor time, to tell slow work from a thread kept waiting.
            t, mine, all_ = time.monotonic(), time.thread_time(), time.process_time()
            try:
                skills, limits, note = self.on_decide(label, pose)
            except Exception as e:   # noqa: B902 - any failure: insert nothing, fly on
                self.get_logger().error(f'decide "{label}" failed: {e!r}')
                skills, limits, note = None, None, f'error: {e}'
            mine = time.thread_time() - mine
            self.get_logger().info(
                f'decide "{label}" took {time.monotonic() - t:.1f} s: {mine:.1f} s of the '
                f"processor here, {time.process_time() - all_ - mine:.1f} s in the node's "
                f'other threads; load {os.getloadavg()[0]:.1f} on {os.cpu_count()} cores')
            self.mission.decide_done(skills, limits, note)

        self.get_logger().info(f'deciding "{label}" (holding position)...')
        self._decide_thread = threading.Thread(target=work, name='decide', daemon=True)
        self._decide_thread.start()
        self._watch(label, self._decide_thread)

    def _watch(self, label: str, thread: threading.Thread) -> None:
        """
        Log where a decision is when Mission stops waiting for it.

        A decision in Gazebo never returned (2026-12-07): its route grew without
        end (explore.sloped). Mission went on home after its 30 s; where the
        thread was had to be found offline.
        """
        def check() -> None:
            frame = sys._current_frames().get(thread.ident) if thread.is_alive() else None
            if frame is not None:
                where = ''.join(traceback.format_stack(frame)[-12:])
                self.get_logger().warn(f'decide "{label}" still running after '
                                       f'{limit:.0f} s, at:\n{where}')
        limit = self.mission.config.decide_timeout
        timer = threading.Timer(limit, check)
        timer.daemon = True
        timer.start()

    def _gimbal_camera(self):
        """
        Return the gimbal camera, subscribing to it at the first use.

        Not before: 1920 x 1080 frames cost to receive. When the gimbal has to
        turn first, frames arrive by the time it is there; when it is there
        already, the photo waits for the first frame. 首次使用时才订阅，不提前订阅，
        因为接收大图有开销。云台需要转动时，到位前画面已经到达；已经到位时，照片等第一帧。
        """
        if self.gimbal_camera is None:
            from .camera import Camera
            self.gimbal_camera = Camera(self, '/gimbal/image_raw')
        return self.gimbal_camera

    def _tidy_cameras(self) -> None:
        """
        Forget a photo the mission no longer waits for, and unsubscribe idle cameras.

        A frame that came after its photo timed out was once saved as that photo:
        the drone had turned towards the next viewpoint, and the photo showed
        something else, judged as the gutter. 照片超时后才到的画面曾被存成这张照片：
        飞机已经转向下一个视点，照片拍的是别处，却被当成水槽判断了。
        """
        cams = [c for c in (self.camera, self.gimbal_camera) if c is not None]
        if self._photo is not None and not self.mission.photo_pending(self._photo):
            for c in cams:
                if c.pending:
                    c.cancel()
                    self.get_logger().warn(f'photo "{self._photo}": no frame in time, '
                                           'dropped')
            self._photo = None
        for c in cams:
            c.tidy()

    def _point_gimbal(self, pitch_deg: float) -> None:
        self._gimbal_camera().warm()       # frames flowing by the time it is there
        self.get_logger().info(f'gimbal to {pitch_deg:.0f} deg')
        self.link.point_gimbal(pitch_deg)

    def _take_photo(self, label: str, state, gimbal: bool = False,
                    attitude: Optional[Tuple[float, float]] = None) -> None:
        pose = self._pose(state)
        camera = self.camera
        if gimbal:
            # Also when the gimbal was there already and never had to turn (Codex,
            # PR 17). 云台本来就在该角度、无需转动时也要有相机。As measured when the photo
            # was first asked for (Output.photo_attitude). 按第一次请求时的实测值。
            pose = (*pose, *(attitude or (state.gimbal_pitch, state.gimbal_roll)))
            camera = self._gimbal_camera()
        if camera is None:
            self.mission.photo_done(False)
            return
        n = len(self.mission.photos) + 1
        path = os.path.join(self.output_dir, f'photo_{n:02d}_{_slug(label)}.jpg')

        def done(ok: bool, info: str) -> None:
            self._photo = None
            if not self.mission.photo_pending(label):
                self.get_logger().warn(f'photo "{label}" came after its time: dropped')
                return
            if ok:
                self.get_logger().info(f'photo "{label}" saved: {info}')
                if self.on_photo is not None:
                    self.on_photo(label, info, pose)
            else:
                self.get_logger().error(f'photo "{label}" failed: {info}')
            self.mission.photo_done(ok)

        self._photo = label
        camera.capture(path, done)


# The charge heard no longer than this before the drone was last armed is the one it
# landed with (px4_link.BATTERY_STALE_S).
BATTERY_AT_END_S = 5.0


def spin_mission(node: MissionNode) -> bool:
    """
    Spin until the mission finishes. Returns True if it landed as planned.

    Call rclpy.init(signal_handler_options=SignalHandlerOptions.NO) first, so
    that Ctrl+C reaches this loop and the node can still command a landing.
    先用 SignalHandlerOptions.NO 初始化 rclpy，Ctrl+C 才能到达这里，节点才能继续降落。
    """
    interrupted = False
    try:
        while rclpy.ok() and not node.mission.finished:
            try:
                rclpy.spin_once(node, timeout_sec=0.1)
            except KeyboardInterrupt:
                if interrupted:
                    node.get_logger().warn('second Ctrl+C, exiting without waiting')
                    break
                interrupted = True
                node.get_logger().warn('Ctrl+C: landing; press again to exit immediately')
                node.mission.request_land()
    finally:
        # What sim/fault_check.py reads: the charge the drone came down with, and the
        # worst PX4 itself said of the battery (0 none, 1 low, 2 critical, 3 emergency).
        # A reading that stopped before the landing is not the charge landed with
        # (Codex, PR 68), and is said to be old; the scorer then has no charge.
        m = node.mission
        if not math.isnan(m.battery) and m.battery_age <= BATTERY_AT_END_S:
            node.get_logger().info(
                f'battery at the end {100 * m.battery:.1f}%, '
                f"PX4's worst battery warning {node.link.battery_warning}")
        elif not math.isnan(m.battery):
            node.get_logger().warn(
                f'the charge at the end is not known: the last reading, '
                f'{100 * m.battery:.1f}%, came {m.battery_age:.0f} s before the landing '
                f"(PX4's worst battery warning {node.link.battery_warning})")
        if node.trace is not None:
            node.trace.close()
        if node.mission.failure:
            node.get_logger().error(f'mission failed: {node.mission.failure}')
        elif node.mission.phase == Phase.DONE:
            node.get_logger().info('mission complete')
    return node.mission.phase == Phase.DONE and not node.mission.failure
