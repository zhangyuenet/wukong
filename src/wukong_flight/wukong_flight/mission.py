# Copyright 2026 Yue Zhang
# SPDX-License-Identifier: Apache-2.0
"""
Execute a plan of skills (see skills.py), as a pure state machine.

This module has no ROS imports on purpose: the node feeds it a VehicleState
snapshot on every tick and executes the Output it returns. That keeps the flight
logic testable without a simulator (see test/test_mission.py).
本模块刻意不依赖 ROS：节点每个周期把飞机状态传进来，再执行返回的输出。
这样飞行逻辑不需要仿真器也能测试。

Frames: PX4 local NED (x north, y east, z down, metres). Plans are written
relative to the takeoff point as (north, east, altitude-up) and converted here.
坐标系：PX4 本地 NED（z 向下）。计划用相对起飞点的（北, 东, 高度）表示，在这里换算。
"""

from dataclasses import dataclass, field, replace
import enum
import math
from typing import Dict, List, Optional, Sequence, Tuple

from .battery import ChargeReading, SuddenDrop
from .emergency import Emergency, Move, State
from .skills import (check_plan, Decide, describe, FLOWN_TOLERANCE, GoTo, Hover, Land, Limits,
                     ReturnHome,
                     Scan, Skill, Takeoff, TakePhoto, TERMINAL)
from .way_down import Ask, Board


class Phase(enum.Enum):
    WAIT_READY = 'wait_ready'   # waiting for PX4 to report a valid, landed vehicle
    PRESTREAM = 'prestream'     # streaming setpoints; PX4 requires this before offboard
    ARMING = 'arming'           # asked for offboard + arm, waiting for both
    RUNNING = 'running'         # executing plan[index]
    BRAKE = 'brake'             # stopping where we are before landing
    HOLD = 'hold'               # hovering for the safety pilot (_hold, _time_out)
    EMERGENCY = 'emergency'     # a sudden battery drop: down by a checked way (emergency.py)
    LAND = 'land'               # ask PX4 to land until it does, then only watch
    DONE = 'done'               # landed and disarmed
    ABORTED = 'aborted'         # stopped commanding; PX4 or a pilot is in charge


class Command(enum.Enum):
    ENGAGE_OFFBOARD = 'engage_offboard'
    ARM = 'arm'
    DISARM = 'disarm'
    LAND = 'land'


@dataclass(frozen=True)
class VehicleState:
    """What the state machine needs to know about the vehicle, in PX4 local NED."""

    t: float                     # seconds, monotonic
    connected: bool              # status and position received recently
    position_valid: bool
    x: float = 0.0
    y: float = 0.0
    z: float = 0.0
    heading: float = 0.0         # radians, 0 = north, +pi/2 = east
    speed: float = 0.0           # m/s, 3D
    armed: bool = False
    offboard: bool = False       # nav_state == OFFBOARD
    landing: bool = False        # nav_state == AUTO_LAND
    landed: bool = True
    # PX4 pre_flight_checks_pass. It also covers the *current* mode, so it is
    # false while PX4 sits in offboard mode without setpoints (e.g. right after a
    # previous mission). Only used to explain a failed arm, never as a gate.
    # 它也检查当前模式：上一次任务结束后 PX4 停在 offboard 模式、没有设定点时为 false。
    preflight_ok: bool = False
    roll: float = 0.0            # radians, body FRD
    pitch: float = 0.0           # radians, nose up positive
    # The gimbal camera's attitude as the gimbal measures it, radians, level
    # being 0 and down negative; NaN without a gimbal or a recent report.
    # 云台相机实测的俯仰和横滚（弧度，水平为 0，向下为负）；没有云台或没有新近报告时为 NaN。
    gimbal_pitch: float = math.nan
    gimbal_roll: float = math.nan
    # PX4's resets of its position estimate that could not be followed (their
    # shift was not seen), so far: after one in flight, positions no longer
    # line up with the plan and the map made before. 至今无法跟随的位置估计重置次数
    # （没看到平移量）：飞行中出现一次，位置就和之前的计划、地图对不上了。
    resets_missed: int = 0
    # The charge left in the battery, 0 to 1; NaN when PX4 has not said.
    battery: float = math.nan
    # When the link received that charge, on the clock of t: it goes on giving the
    # last one for some seconds (px4_link, BATTERY_STALE_S), and a charge taken for
    # new on every step would be reckoned on from too late and at too low a rate.
    # NaN: received at t.
    battery_t: float = math.nan


@dataclass(frozen=True)
class Setpoint:
    x: float
    y: float
    z: float
    yaw: float


@dataclass
class Output:
    setpoint: Optional[Setpoint] = None   # None: do not stream offboard setpoints
    commands: List[Command] = field(default_factory=list)
    events: List[str] = field(default_factory=list)   # human-readable log lines
    photo: Optional[str] = None           # take a photo now, with this label
    photo_gimbal: bool = False            # ... with the gimbal camera, not the forward one
    # The gimbal's (pitch, roll) measured at its first asking, radians: asked again, the
    # photo still has it, though the gimbal's report may be late by then (it was not
    # turned since). 第一次请求时实测的云台（俯仰，横滚）：再次请求时沿用（其间没有转动），
    # 那时云台的报告可能已经过时。
    photo_attitude: Optional[Tuple[float, float]] = None
    # A photo is coming, with this camera (True: the gimbal's): subscribe to it now,
    # so that frames flow by the time it is asked for. 即将拍照：现在就订阅相应的相机。
    photo_soon: Optional[bool] = None
    gimbal: Optional[float] = None        # turn the gimbal camera to this pitch, degrees
    scan: Optional[str] = None            # capture a depth frame now, with this label
    decide: Optional[str] = None          # ask the mission layer for the next skills
    # What a scorer needs of a sudden battery drop and what followed: (kind, fields).
    records: List[Tuple[str, dict]] = field(default_factory=list)


@dataclass(frozen=True)
class MissionConfig:
    tolerance: float = 0.5                 # m, distance that counts as "reached"
    yaw_tolerance: float = 0.1             # rad (~6 deg)
    max_speed: float = 3.0                 # m/s, how fast the setpoint moves
    # How fast the heading sent turns, rad/s. A turn takes its torque from the lift: the
    # simulated drone hovers at 83% of its thrust, and told to turn by 180 degrees at once
    # it spun at 115 degrees/s, its motors at their limit, and sank 1 to 2 m, with a stop
    # amid the turn too (20261224-031402, -040312).
    turn_rate: float = math.radians(45.0)
    settle_speed: float = 0.3              # m/s, must be this still to decide
    # Photos: which part of a gutter photo is judged comes from the pose
    # recorded with it, and the gutter sits only ~6 deg above the frame's
    # bottom edge. "Arrived" (within tolerance) can still mean 1.5 m/s and 7 deg
    # of tilt; at 0.3 m/s a photo was once taken 0.35 m high, braking after a
    # descent, and the gutter's near end fell out of the picture. No tilt limit:
    # wind holds a hovering drone tilted, and the recorded pose has the tilt.
    # 拍照：水槽照片判断哪一部分要用拍照时记录的位姿来算，而水槽离画面底边只有约 6 度。
    # “到达”（在 tolerance 以内）时速度可能还有 1.5 m/s、倾斜 7 度；原来速度低于 0.3 m/s
    # 就拍，曾在下降后刹车、还高出 0.35 米时拍下，水槽近端出了画面。不限制倾斜：
    # 有风时悬停本来就是斜的，记录的位姿里有倾斜角。
    photo_tolerance: float = 0.2           # m from the viewpoint
    photo_settle_speed: float = 0.15       # m/s
    photo_settle_time: float = 0.5         # s, continuously that still
    photo_timeout: float = 5.0             # s, give up on one photo or scan after this
    # A photo with no frame by then is asked for again this many times first: a
    # camera just subscribed was once not matched within 5 s. 照片超时后先重试这么多次：
    # 刚订阅的相机曾在 5 秒内没有完成匹配。
    photo_retries: int = 1
    # A gimbal photo waits for the gimbal to be measured within this of the
    # pitch asked for, asking again every gimbal_retry, and gives up after
    # gimbal_timeout at the viewpoint. 云台照片等云台实测角度到位；每隔 gimbal_retry
    # 重发一次指令，在视点等待超过 gimbal_timeout 就放弃。
    gimbal_tolerance: float = 2.0          # degrees
    gimbal_retry: float = 1.0              # s
    gimbal_timeout: float = 8.0            # s
    decide_timeout: float = 30.0           # s, then go on with the plan as it is
    # Depth scans need the vehicle still: braking tilts it by several degrees,
    # which is metres of error at 15 m. They are converted with the pose at
    # the moment of the image, tilt included, so still means not moving, not
    # exactly on target: in Gazebo a hovering x500 bobs at about 0.1 m/s and
    # settles 0.5-1 degree off the heading asked for. 深度扫描要求静止：刹车时机身
    # 倾斜几度，在 15 米处就是几米的误差。扫描按成像时刻的位姿（含倾斜）转换，所以
    # “静止”指不在动，而不是正好对准：Gazebo 中悬停的 x500 上下晃动约 0.1 m/s，
    # 航向停在离目标 0.5–1 度处。
    scan_settle_speed: float = 0.15        # m/s
    scan_yaw_tolerance: float = 0.035      # rad (2 deg)
    scan_settle_time: float = 1.0          # s, continuously still before scanning
    scan_settle_timeout: float = 10.0      # s at the point, then scan anyway
    prestream_time: float = 1.0            # s of setpoints before asking for offboard
    command_retry: float = 1.0             # s between repeated mode/arm/land commands
    ready_timeout: float = 60.0            # s to wait for PX4 to be ready
    arm_timeout: float = 10.0
    # A skill taking this much longer than its leg at max_speed (and its hover or
    # decision): something keeps the drone from getting there. It holds for the
    # safety pilot, then goes back the way it came (_time_out). It used to land where
    # it was: in Gazebo (row_middle, 2026-11-21) that was on a roof it had flown into
    # and sat on for nearly 30 s. On the way back, it still lands where it is.
    leg_timeout: float = 30.0              # s per leg, on top of distance / max_speed
    brake_speed: float = 0.3               # m/s, slow enough to start landing
    brake_timeout: float = 5.0             # s, land anyway after this long
    # When neither a decision's plan nor what was left of the old one passes
    # the check on the latest map: hover this long for the safety pilot, then
    # go back the way it came and land at the takeoff point (_back_out;
    # OBSTACLE_AVOIDANCE.md L5).
    handover_wait: float = 60.0            # s
    # Simulation only, to fly the hold and what follows it: hold at this decision
    # (counted from 1) as if its plan had failed the check. 0: never.
    hold_at_decision: int = 0
    # Simulation only, likewise: time this go-to leg out once the drone is halfway
    # along, as if it had stopped getting anywhere. Counted from 1 among the legs of
    # 2 m or more (many only turn in place). 0: never.
    time_out_at_leg: int = 0
    # PX4 reporting no valid position (its estimator lost it): hold the last
    # setpoint this long, then land where it is; without a position nothing better
    # can be flown.
    contact_grace: float = 1.0             # s
    # No fresh vehicle state at all: hover on the last setpoint this long, and fly
    # on if PX4 is heard again still armed and in offboard; only then land where it
    # is. In Gazebo the whole simulation pauses when the virtual machine stalls (up
    # to 13.8 s seen): landing after 1 s cut 27 of the flights kept by 2026-12-13
    # short, one onto a roof. On a drone, PX4 not hearing the setpoints either is
    # left to its offboard-loss failsafe; hearing them, it holds the last one. The
    # wait is taken off the mission's clock: no timer counts it.
    lost_wait: float = 30.0                # s
    # Landing without any word from PX4 for this long: stop, PX4's failsafe is in charge.
    # 降落阶段持续这么久收不到 PX4 的消息：结束任务，由 PX4 的失效保护处置。
    lost_timeout: float = 60.0             # s
    # PX4 must switch to its land mode within this long; after that we stop
    # asking and stop the setpoints, and PX4's offboard-loss failsafe decides.
    # PX4 须在这段时间内进入降落模式；否则不再请求、停发设定点，由 PX4 的失效保护处置。
    land_confirm_timeout: float = 10.0     # s
    # Once PX4 is landing we only watch: stop watching after this long, so a
    # landing that never ends does not hang the mission. 20 m takes about 20 s.
    # 进入降落模式后只观察；超过这段时间仍未落地就结束任务，避免一直挂着。
    land_timeout: float = 120.0            # s
    # The battery budget (OBSTACLE_AVOIDANCE.md L5 and section 5): the charge left
    # must cover getting to where the drone is going, the way back from there
    # (_way_back, the way this class goes home), one wait for the safety pilot
    # (handover_wait), the landing, and this reserve. Once it does not, the drone
    # goes back the way it came at once (_back_out). The standard is to land with
    # 15% or more; battery_margin is for what the estimate leaves out (a rate that
    # rises on the way, the stops at each point taking longer).
    battery_reserve: float = 0.15          # of a full charge
    battery_margin: float = 0.03
    # The charge a second of flight takes, until it has been measured over
    # battery_measure seconds of this flight: a full charge in 15 min. Then the
    # higher of the rate since takeoff and the rate over the last battery_window.
    battery_rate: float = 1.0 / 900.0      # of a full charge, a second
    battery_measure: float = 20.0          # s
    battery_window: float = 60.0           # s
    # Measured on the way home of log/eval_m2/20261220-150925 (23 legs and 133 m in
    # 71 s, then 4.5 m down, touched and disarmed in 12 s): 1.2 s a leg on top of
    # its length at max_speed, and 0.4 m/s for the landing as a whole.
    # A leg takes the longest of its parts (_leg_time): its length at max_speed, what it
    # goes down at descent_speed (PX4's MPC_Z_V_AUTO_DN; it climbs at max_speed), its turn
    # at turn_rate; and this. Of 618 legs flown in Gazebo at 45 degrees/s (20261224-041422
    # to -045259) the most any took on top was 1.9 s.
    battery_stop: float = 2.0              # s a leg takes on top of that
    descent_speed: float = 1.5             # m/s, going down on a leg
    battery_descent: float = 0.4           # m/s, PX4's landing, to disarmed
    # A reading that stops (OBSTACLE_AVOIDANCE.md L5). A sample is the reading for
    # battery_fresh seconds (PX4 itself calls a battery unhealthy 5 s after its last
    # status). Without one: no takeoff; in flight, home at once unless this flight
    # has measured a rate of its own (battery_measure), and then budgeted on the
    # charge reckoned from the last sample (Mission.charge), and home battery_silent
    # after it whatever that says: a reckoning is no reading.
    battery_fresh: float = 5.0             # s
    battery_silent: float = 30.0           # s

    def __post_init__(self) -> None:
        if self.tolerance <= 0 or self.max_speed <= 0:
            raise ValueError('tolerance and max_speed must be positive')


class PlanRejected(ValueError):
    """The plan failed check_plan(); the vehicle will not arm."""

    def __init__(self, errors: Sequence[str]) -> None:
        super().__init__('plan rejected: ' + '; '.join(errors))
        self.errors = list(errors)


def waypoints_from_flat(values: Sequence[float]) -> Tuple[Tuple[float, float, float], ...]:
    """[n1, e1, a1, n2, e2, a2, ...] -> ((n1, e1, a1), ...). ROS params have no nested lists."""
    if len(values) % 3 != 0:
        raise ValueError('waypoints must have 3 numbers per point: north, east, altitude')
    return tuple(
        (float(values[i]), float(values[i + 1]), float(values[i + 2]))
        for i in range(0, len(values), 3))


def waypoint_plan(takeoff_altitude: float, waypoints: Sequence[Tuple[float, float, float]],
                  hold_time: float) -> List[Skill]:
    """Takeoff, visit each (north, east, altitude) and hover there, then land."""
    plan: List[Skill] = [Takeoff(takeoff_altitude)]
    for north, east, alt in waypoints:
        plan += [GoTo(north, east, alt), Hover(hold_time)]
    plan.append(Land())
    return plan


def _wrap(angle: float) -> float:
    return (angle + math.pi) % (2 * math.pi) - math.pi


FLYING_PHASES = (Phase.RUNNING, Phase.BRAKE, Phase.HOLD, Phase.EMERGENCY)


def _heading(leg: GoTo, yaw: float) -> float:
    """Return the heading a leg ends with (NED: 0 = north, pi/2 = east), from yaw before it."""
    if leg.look_at is None:
        return yaw
    n, e = leg.look_at[0] - leg.north, leg.look_at[1] - leg.east
    return math.atan2(e, n) if math.hypot(n, e) > 0.1 else yaw


class Mission:
    """Run a checked plan. Call step() at a fixed rate (>= 10 Hz)."""

    def __init__(self, plan: Sequence[Skill], config: MissionConfig = MissionConfig(),
                 limits: Limits = Limits(), frame: str = 'takeoff',
                 start: Optional[Tuple[float, float]] = None) -> None:
        """
        Check the plan; raise PlanRejected if it may not fly.

        frame 'takeoff': north/east relative to the takeoff point.
        frame 'local': north/east in PX4's local frame (as on a map); start must
        then be the vehicle's current (north, east), and the mission aborts
        before arming if the vehicle is no longer there.
        frame='local' 时 start 是飞机当前位置；起飞前飞机若已不在那里则放弃任务。
        """
        if frame not in ('takeoff', 'local'):
            raise ValueError(f'unknown frame {frame}')
        if frame == 'local' and start is None:
            raise ValueError("frame 'local' needs the start position")
        self.frame = frame
        self.start = (0.0, 0.0) if frame == 'takeoff' else start
        check = check_plan(plan, limits, self.start)
        if not check.ok:
            raise PlanRejected(check.errors)
        self.plan = list(plan)
        self.limits = limits
        self.config = config
        self.phase = Phase.WAIT_READY
        self.index = 0                      # current skill
        self.failure: Optional[str] = None  # why the mission did not complete
        self.photos: List[Tuple[str, bool]] = []   # (label, taken)
        self.scans: List[Tuple[str, bool]] = []
        # (label, accepted, errors): what happened at each Decide skill
        self.decisions: List[Tuple[str, bool, List[str]]] = []
        # The points flown through, in plan coordinates: each takeoff and go-to reached.
        # A decision's plan is checked with them (check_plan, flown). 飞过的点（计划坐标）：
        # 每次到达的起飞高度和目标点。检查飞行中决定的计划时用到（check_plan 的 flown）。
        self.flown: List[Tuple[float, float, float]] = []
        self._phase_start: Optional[float] = None
        self._skill_start = 0.0
        self._leg_limit = math.inf
        self._last_command_t = -math.inf
        self._last_t: Optional[float] = None
        self._home: Optional[Setpoint] = None
        self._missed_at_home = 0        # resets_missed when home was set
        self._target: Optional[Setpoint] = None     # where the current skill goes
        self._carrot: Optional[Setpoint] = None     # setpoint sent, moving at max_speed
        self._asked_t: Optional[float] = None        # photo/scan/decide request sent
        self._gimbal_t = -math.inf                   # gimbal command last sent
        self._retries = 0                            # photo asked again, this skill
        self._measuring = False                      # this skill done, the drain not known yet
        self._attitude: Optional[Tuple[float, float]] = None   # the gimbal's at the asking
        self._still_since: Optional[float] = None
        self._over_since: Optional[float] = None     # over the landing point since
        self._answered = False
        self._answer: object = None
        self._land_requested = False
        self._lost_since: Optional[float] = None     # no fresh, valid vehicle state since
        self._waited = 0.0       # s waited for PX4 and flown on from: off the mission's clock
        self._legs = 0           # go-to legs of 2 m or more started (time_out_at_leg)
        self._test_left = -1.0       # m left on this leg when it is timed out for a test
        self._backing_out = False    # flying the way back (_back_out)
        self._landing_since: Optional[float] = None  # PX4 first seen in its land mode
        # The battery (battery.py): the sample, the rate and what holds with no
        # reading, on one clock (_clock): the link's own, s.t as step is given it.
        # Never the mission's, which leaves out the waits for PX4 (_waited): the
        # charge is spent through a wait too. No time is ever taken off it: with the
        # waits taken off the rates' times as well, a sample received after a wait
        # fell back onto the first and the rate learnt was lost (Codex, PR 72).
        self._clock = -math.inf
        self._reading = ChargeReading(
            config.battery_rate, config.battery_measure, config.battery_window,
            config.battery_fresh, config.battery_silent)
        self._armed_t = -math.inf        # when PX4 was last seen armed
        self._back: Tuple[int, List[GoTo]] = (-1, [])      # the way back from the last point
        self._ways: Tuple[object, List[GoTo], Optional[List[GoTo]]] = (None, [], None)
        self._homebound = False     # found on the plan's own way home, the shortest: fly on
        self._flying_out: Optional[int] = None    # the leg flown out before the way back
        # What this mission and the keeper of the ways down tell each other (way_down.py).
        self.board = Board()
        # A charge that falls at once (docs/designs/sudden-battery-drop.md): told apart by
        # samples of its own, and from then on flown by the emergency, not by the plan.
        self.drop = SuddenDrop(config.battery_rate)
        self.emergency: Optional[Emergency] = None
        self._speed = config.max_speed   # how fast the emergency's setpoint moves
        self._ends_by_check = False      # braking for a check of its own, which stands
        self._at: Tuple[float, float, float] = (0.0, 0.0, 0.0)    # last heard, plan coordinates

    # -- public -------------------------------------------------------------

    @property
    def finished(self) -> bool:
        return self.phase in (Phase.DONE, Phase.ABORTED)

    def request_land(self) -> None:
        """Ask to stop the mission and land (e.g. on Ctrl+C). Applied on the next step."""
        self._land_requested = True

    def photo_pending(self, label: str) -> bool:
        """Whether the mission is waiting for the photo with this label right now."""
        return self._waiting_for(TakePhoto, label)

    def scan_pending(self, label: str) -> bool:
        """Whether the mission is waiting for the depth scan with this label right now."""
        return self._waiting_for(Scan, label)

    def _waiting_for(self, kind: type, label: str) -> bool:
        if self.finished or self.index >= len(self.plan):
            return False
        s = self.plan[self.index]
        return (isinstance(s, kind) and s.label == label and self._asked_t is not None
                and not self._answered)

    def photo_done(self, ok: bool = True) -> None:
        """Tell the mission the photo it asked for has been taken (or failed)."""
        self._answer = ok
        self._answered = True   # set last: may be called from another thread

    def scan_done(self, ok: bool = True) -> None:
        """Tell the mission the depth scan it asked for has been captured (or failed)."""
        self._answer = ok
        self._answered = True   # set last: may be called from another thread

    def decide_done(self, skills: Optional[Sequence[Skill]],
                    limits: Optional[Limits] = None, why: str = '') -> None:
        """
        Answer a Decide skill: the skills to insert, or None to insert nothing.

        Skills ending with ReturnHome or Land replace the rest of the plan
        (the decision then gives its own complete, checked way home); other
        skills are inserted before the rest.

        limits replaces the mission's limits from now on (e.g. a no-fly box
        measured by perception instead of a rough one). Both are checked
        together, on the next step, before anything changes.
        可以同时替换限制（例如用感知测得的禁飞区代替粗略的），在下一步一起检查。
        """
        self._answer = (list(skills) if skills else None, limits, why)
        self._answered = True   # set last: called from a worker thread

    @property
    def has_home(self) -> bool:
        """Tell whether the takeoff point is known (plan coordinates are measured from it)."""
        return self._home is not None

    def plan_position(self, s: VehicleState) -> Tuple[float, float, float]:
        """PX4 local NED -> plan coordinates (north, east, altitude)."""
        assert self._home is not None
        alt = self._home.z - s.z
        if self.frame == 'local':
            return s.x, s.y, alt
        return s.x - self._home.x, s.y - self._home.y, alt

    def hold_position(self, s: VehicleState) -> Tuple[float, float, float]:
        """
        Where the vehicle is meant to be (the current target), in plan coordinates.

        In-flight decisions are checked from here, so plan them from here too:
        the vehicle itself hovers up to the arrival tolerance away.
        飞行中的决定从目标点开始检查，所以也要从目标点开始规划；飞机本身悬停时可能偏开
        到达容差那么远。
        """
        if self._target is None:
            return self.plan_position(s)
        return self.plan_position(replace(s, x=self._target.x, y=self._target.y,
                                          z=self._target.z))

    def to_ned(self, north: float, east: float, altitude: float) -> Tuple[float, float, float]:
        """Plan coordinates -> PX4 local NED setpoint."""
        assert self._home is not None
        if self.frame == 'local':
            return north, east, self._home.z - altitude
        return self._home.x + north, self._home.y + east, self._home.z - altitude

    # -- helpers ------------------------------------------------------------

    def _enter(self, phase: Phase, s: VehicleState, out: Output, why: str = '') -> None:
        self.phase = phase
        self._phase_start = s.t
        self._last_command_t = -math.inf
        out.events.append(f'-> {phase.value}' + (f' ({why})' if why else ''))

    def _elapsed(self, s: VehicleState) -> float:
        return s.t - (self._phase_start if self._phase_start is not None else s.t)

    def _retry_due(self, s: VehicleState) -> bool:
        if s.t - self._last_command_t >= self.config.command_retry:
            self._last_command_t = s.t
            return True
        return False

    def _abort(self, s: VehicleState, out: Output, why: str) -> None:
        self.failure = why
        self._enter(Phase.ABORTED, s, out, why)

    def _stop_here(self, s: VehicleState) -> Setpoint:
        """Return the setpoint to stop at: the position, the heading as far as it has turned."""
        assert self._carrot is not None
        return Setpoint(s.x, s.y, s.z, self._carrot.yaw)

    def _brake(self, s: VehicleState, out: Output, why: str) -> None:
        """
        Hold the current position until the vehicle has stopped, then land.

        PX4's land mode descends wherever the vehicle is, but keeps its momentum:
        in simulation a stop at 7 m/s drifted 30 m before touchdown.
        PX4 的降落模式不会先刹车，7 m/s 时中断会再滑出约 30 米，所以先悬停再降落。
        """
        assert self._target is not None
        self.failure = self.failure or why      # landing before the plan is done
        here = self._stop_here(s)
        self._target = self._carrot = here
        self._enter(Phase.BRAKE, s, out, why)

    def _hold(self, s: VehicleState, out: Output, why: str) -> None:
        """
        Hover at the current target and wait for the safety pilot (OBSTACLE_AVOIDANCE.md L5).

        A pilot taking over switches out of offboard, and the mission stops
        commanding (the flying-phase checks). After handover_wait it goes back
        the way it came (_back_out).
        悬停在当前目标点，等安全飞手接管；飞手切出 offboard 后任务停止发指令。
        """
        assert self._target is not None
        self.failure = self.failure or why
        out.records.append(('hold', {'skill': self.index, 'why': why,
                                     'position': self.plan_position(s)}))
        self._enter(Phase.HOLD, s, out, why)

    @property
    def battery(self) -> float:
        """Return the last charge received, 0 to 1; NaN where none was."""
        return self._reading.last

    def drain(self, s: VehicleState) -> float:
        """
        Return the charge a second of flight takes, measured on this flight if it can be.

        With a reading: the rate measured, battery_rate until there is one. With
        none: the rate the charge is reckoned with (ChargeReading.rate).
        """
        if not self._reading.fresh(self._clock):
            return self._reading.rate()
        return self._reading.measured() or self.config.battery_rate

    def charge(self, s: VehicleState) -> float:
        """Return the charge the budget is kept on: the last sample, reckoned on to now."""
        return self._reading.charge(self._clock)

    def battery_needed(self, s: VehicleState) -> Tuple[float, float]:
        """
        Return (the charge needed from here to the ground at home, the seconds it is for).

        To the point the drone is going to, back from there the way it came, one
        wait for the safety pilot, and the landing; without the reserve. Going to
        above the takeoff point, or to a point it has been at, the way back is the
        way from there (_way_back). Where the rest of the plan is itself the way
        home and the shorter one (_rest_home), it is that way. This is what going
        on costs: the shorter of the ways 'on' and 'plan' of _ways_home.
        """
        cfg = self.config
        assert self._target is not None and self._home is not None
        if self.phase == Phase.HOLD and not self._backing_out:
            # Holding for the pilot: what follows is the rest of the wait and then
            # the way back from here through the last point reached (_back_out),
            # whatever the plan had next (Codex, PR 68: a leg home that timed out 5 m
            # from home was budgeted 80 s, and the hold and the way back took 196 s).
            seconds = max(0.0, cfg.handover_wait - self._elapsed(s)) + self._time_back(s)
            return self.drain(s) * seconds, seconds
        ways = self._ways_home(s)
        seconds = min(t for k, t in ways.items() if k != 'back') + cfg.handover_wait
        return self.drain(s) * seconds, seconds

    def _ways_home(self, s: VehicleState) -> Dict[str, float]:
        """
        Return the seconds each way home open to the drone now takes, from where it is.

        back: stop, to the last point reached, and the way it came from there (_back_out).
        on: to the point it is going to, and the way back from there; shorter than
            back where the leg closes a loop of the trail.
        plan: to that point and on by the rest of the plan, where that is only legs
            home and a landing over the takeoff point (_rest_home).
        Each is the whole of it from here, so that they can be compared (Codex, PR 68,
        three findings: ways compared from different places).
        """
        assert self._target is not None and self._home is not None and self._carrot is not None
        t, here = self._target, self.plan_position(s)
        off = (0.0, 0.0) if self.frame == 'local' else (self._home.x, self._home.y)
        goal = (round(t.x - off[0], 2), round(t.y - off[1], 2), round(self._home.z - t.z, 2))
        key = (len(self.flown), goal, self.index, len(self.plan))
        if self._ways[0] != key:
            # Each is a way that ends on the ground as it will be flown: a point over
            # the takeoff point is the way home only if the plan lands from it (Codex,
            # PR 68: with work and legs after it, it was taken for the plan's way home,
            # the plan was flown on unbudgeted, and the drone landed with 11.9%).
            self._ways = (key, self._legs_through(goal, self._way_back(self.flown + [goal])),
                          self._rest_home(goal))
        _, on, rest = self._ways
        there = self._leg_time(here, goal, self._carrot.yaw, t.yaw)
        ways = {'back': self._time_back(s), 'on': there + self._way_time(goal, t.yaw, on)}
        if rest is not None:
            ways['plan'] = there + self._way_time(goal, t.yaw, rest)
        return ways

    def _time_back(self, s: VehicleState) -> float:
        """Return the seconds to stop here, go back to the last point reached, and home."""
        assert self._carrot is not None
        here, last = self.plan_position(s), self.flown[-1]
        if self._back[0] != len(self.flown):
            self._back = (len(self.flown), self._legs_through(last, self._way_back()))
        legs = self._back[1]
        if math.dist(here, last) >= self.config.tolerance:
            legs = self._legs_through(here, [last]) + legs
            return self._way_time(here, self._carrot.yaw, legs)
        return self.config.battery_stop + self._way_time(last, self._carrot.yaw, legs)

    def _leg_time(self, a: Tuple[float, float, float], b: Tuple[float, float, float],
                  yaw: float, to: float) -> float:
        """Return the seconds a leg from a to b takes, turning from a heading to another."""
        cfg = self.config
        return max(math.dist(a, b) / cfg.max_speed, (a[2] - b[2]) / cfg.descent_speed,
                   abs(_wrap(to - yaw)) / cfg.turn_rate)

    def _way_time(self, here: Tuple[float, float, float], yaw: float,
                  legs: Sequence[GoTo]) -> float:
        """Return the seconds to fly legs from here, heading yaw, and land from the last."""
        cfg, seconds = self.config, 0.0
        for leg in legs:
            to, turned = (leg.north, leg.east, leg.altitude), _heading(leg, yaw)
            seconds += self._leg_time(here, to, yaw, turned) + cfg.battery_stop
            here, yaw = to, turned
        return seconds + here[2] / cfg.battery_descent

    @staticmethod
    def _legs_through(here: Sequence[float], way: Sequence[Tuple[float, float, float]]
                      ) -> List[GoTo]:
        """Return the legs through way from here, each facing the way it goes (_back_out)."""
        legs = []
        for p in way:
            legs.append(GoTo(*p, look_at=(2 * p[0] - here[0], 2 * p[1] - here[1])))
            here = p
        return legs

    def _rest_home(self, goal: Tuple[float, float, float]) -> Optional[List[GoTo]]:
        """
        Return the legs the rest of the plan flies from goal, if it is only the way home.

        Only legs after the skill being flown, ending with ReturnHome or Land over the
        takeoff point: no photo, scan, hover or decision left. HouseTask plans the way
        home as such legs; turning back along the whole trail from one of them, 5 m from
        home, flew 135 m more (Codex, PR 68).
        """
        legs, at = [], goal
        for skill in self.plan[self.index + 1:]:
            over = math.hypot(at[0] - self.start[0], at[1] - self.start[1])
            if isinstance(skill, GoTo):
                legs.append(skill)
                at = (skill.north, skill.east, skill.altitude)
            elif isinstance(skill, ReturnHome):
                if over >= self.config.tolerance:      # else it only lands from there
                    legs.append(GoTo(self.start[0], self.start[1], at[2]))
                return legs
            elif isinstance(skill, Land):
                return legs if over < self.config.tolerance else None
            else:
                return None
        return None

    def _battery_short(self, s: VehicleState) -> bool:
        """Whether the charge left no longer covers going on and coming home (battery_needed)."""
        charge = self.charge(s)
        if math.isnan(charge) or not self._budgeted():
            return False
        cfg = self.config
        return charge - self.battery_needed(s)[0] < cfg.battery_reserve + cfg.battery_margin

    def _budgeted(self) -> bool:
        """
        Whether the battery can still change what the drone does.

        Not before it has flown anywhere; not once it is going back the way it came, has
        been found on the shortest way home already (_low_battery), or flies the plan's
        own ReturnHome or Land, straight to the takeoff point. Holding for the pilot it
        can: the hold may be cut short.
        """
        if not self.flown or self._backing_out or self.phase not in (Phase.RUNNING, Phase.HOLD):
            return False
        if self.phase == Phase.HOLD:
            return True
        return not self._homebound and not isinstance(self.plan[self.index], (ReturnHome, Land))

    @property
    def backing_out(self) -> bool:
        """Tell whether the drone is going back the way it came, to land (_back_out)."""
        return self._backing_out

    @property
    def battery_age(self) -> float:
        """
        Return how long before the drone was last armed the charge (battery) was heard, s.

        Near zero: the charge is the one it landed with. More: the reading stopped
        that long before the landing, and what was left then is not known.
        """
        return max(0.0, self._armed_t - self._reading.at)

    def _battery_lost(self, s: VehicleState) -> str:
        """Say why a flight with no reading can no longer go on, '' where it can."""
        return self._reading.lost(self._clock) if self._budgeted() else ''

    def _low_battery(self, s: VehicleState, out: Output, why: str = '') -> None:
        """
        Go home by the shortest way open from here: the battery covers no more, or is not known.

        Of _ways_home: back the way it came, at once; or on to the end of the leg and
        back from there; or by the plan's own legs home, leaving the work before them.
        Holding for the pilot, only the first is open. So too before the drain is measured:
        the drone is still over the takeoff point (_unmeasured) and lands there, though a
        plan that goes down and away may be the sooner one on the ground. A drone found on
        the plan's way home already flies on, and the battery is not asked again: nothing
        is shorter.
        """
        assert self._target is not None
        if not why:
            need, seconds = self.battery_needed(s)
            at = f'{100 * self.charge(s):.0f}%'
            if not self._reading.fresh(self._clock):
                at = (f'about {100 * self.charge(s):.0f}%, reckoned with no reading for '
                      f'{self._clock - self._reading.at:.0f} s from the last, '
                      f'{100 * self.battery:.0f}%')
            why = (f'battery at {at}: the way home, a wait and the landing '
                   f'take {seconds:.0f} s and {100 * need:.0f}% at '
                   f'{6000 * self.drain(s):.1f}% a minute, to land with '
                   f'{100 * self.config.battery_reserve:.0f}%')
        skill = self.plan[self.index]
        ways = {'back': 0.0}
        if self.phase == Phase.RUNNING and self._reading.timed():
            ways = self._ways_home(s)
        if not isinstance(skill, GoTo):
            ways.pop('on', None)        # at work: there is no leg to fly out
        # Back the way it came unless another way is shorter by more than a second; of
        # the others the plan's own, where they are the same (a leg to the takeoff point).
        first = {'back': 1.0, 'plan': 0.5, 'on': 0.0}
        way = min(ways, key=lambda k: ways[k] - first[k])
        # Before anything changes: what a scorer matches with where the drone truly was.
        out.records.append(('budget', {
            'way': way, 'skill': self.index, 'phase': self.phase.value, 'doing': describe(skill),
            'position': self.plan_position(s), 'charge': self.charge(s), 'why': why}))
        if way == 'plan' and isinstance(skill, GoTo):
            self._homebound = True
            out.events.append(f"{why}: on the plan's own way home already, "
                              f'{ways["plan"]:.0f} s to the ground; flying on')
            return
        self.failure = self.failure or why
        if way == 'plan':
            # An answer that comes late is for a skill no longer flown.
            self._homebound = True
            out.events.append(f'{why}: leaving "{describe(skill)}" for the plan\'s own way home')
            self._next_skill(s, out)
        elif way == 'on':
            self._back_out(s, out, why, after=(skill.north, skill.east, skill.altitude))
        else:
            self._target = self._carrot = self._stop_here(s)
            self._back_out(s, out, why)

    def _test_due(self, s: VehicleState) -> bool:
        """Whether a leg timed out for a test (time_out_at_leg) is halfway along now."""
        t = self._target
        return (self._test_left >= 0 and t is not None
                and math.dist((s.x, s.y, s.z), (t.x, t.y, t.z)) <= self._test_left)

    def _time_out(self, s: VehicleState, out: Output) -> None:
        """
        Give up on the current skill: hold where the drone is, then go back the way it came.

        Whatever keeps it from getting there (a roof or a crown it is pressed
        against, a wind it cannot fly into), where it is is no place to land.
        Holding there, not pressing on, also stops pushing into what it touches.
        Timed out on the way back, it lands where it is: there is no other way left.
        """
        assert self._target is not None
        why = f'skill {self.index + 1} timed out'
        if self._test_left >= 0:
            why += f' (for a test: leg {self._legs}, MissionConfig.time_out_at_leg)'
        if self._backing_out and self.index == self._flying_out:
            # The leg being flown out before the way back (_low_battery) is not one
            # flown before, and the way it came is still open behind the drone: take
            # that, at once (the hold for the pilot was given up with the battery).
            self._flying_out, self._backing_out = None, False
            self._target = self._carrot = self._stop_here(s)
            self._back_out(s, out, f'{why} on the leg flown out for the battery')
            return
        if self._backing_out:
            self._brake(s, out, f'{why} on the way back: landing where it is')
            return
        self._target = self._carrot = self._stop_here(s)
        self._hold(s, out, why)

    def _way_back(self, flown: Optional[Sequence[Tuple[float, float, float]]] = None
                  ) -> List[Tuple[float, float, float]]:
        """
        Return the points to fly through, in order, back to above the takeoff point.

        The points flown through (flown), from the last back to the first. The
        setpoint moves straight from one target to the next, so each leg between
        two of them was flown already, this way or the other. Where the trail came
        back to a point it had passed before (within the arrival tolerance), the
        loop it flew in between is left out. Where the rest of the way stays above
        the takeoff point, it ends at the first point of it, to land from there:
        the drone has flown through every height below it there, taking off and
        going up and down. (The owner's scene went down to 2 m for photos of the
        house after taking off to 6 m, then up to 14.9 m.)
        """
        pts, tol = self.flown if flown is None else flown, self.config.tolerance
        way: List[Tuple[float, float, float]] = []
        i = len(pts) - 1
        while i > 0:
            i = next(k for k in range(i + 1) if math.dist(pts[k], pts[i]) < tol) - 1
            if i >= 0:
                way.append(pts[i])

        def over_home(p: Tuple[float, float, float]) -> bool:
            return math.hypot(p[0] - self.start[0], p[1] - self.start[1]) < tol

        seq = [pts[-1]] + way
        while len(seq) > 1 and over_home(seq[-1]) and over_home(seq[-2]):
            seq.pop()
        return seq[1:]

    def _back_out(self, s: VehicleState, out: Output, why: str,
                  after: Optional[Tuple[float, float, float]] = None) -> None:
        """
        Go back the way it came and land at the takeoff point (after a hold nobody took over).

        Each leg was flown already (_way_back), so the way back keeps to space the
        drone has been through, whatever the latest map says of it: what closed
        the way may only be a margin, and the map may be wrong. It cannot guard
        against something moved into the way since (a branch blown in), an
        accepted risk (OBSTACLE_AVOIDANCE.md L5), as when depth fails. Each leg
        faces the way it goes, so the forward camera looks along it.
        Landing where it held was the last resort before: in Gazebo (the owner's
        scene, 2026-12-12) a hold above the back of the house came down on the
        roof, 7.4 m up. A neighbour's roof edge, taken for a bare crown, had put
        its 4.5 m margin over the way the drone had just come.

        after: the end of the leg being flown, to fly it out first and go back from
        there (_low_battery, where that is the shorter way).
        """
        if not self.flown:          # not off the ground yet: nothing to go back along
            self._brake(s, out, f'{why}: landing here')
            return
        here = self.hold_position(s)
        way = self._way_back()
        if after is not None:
            here, way = after, self._way_back(self.flown + [after])
        elif math.dist(here, self.flown[-1]) >= self.config.tolerance:
            # Held part way along a leg (it timed out): back along it first.
            way = [self.flown[-1]] + way
        else:
            here = self.flown[-1]
        self.plan = self.plan[:self.index + 1] + self._legs_through(here, way) + [Land()]
        self._backing_out = True
        length = 0.0
        for p in way:
            length, here = length + math.dist(here, p), p
        # What a scorer holds the way flown against: the points, and the seconds budgeted
        # from here to disarmed.
        out.records.append(('return', {
            'skill': self.index, 'why': why, 'position': self.plan_position(s),
            'way': ([] if after is None else [after]) + way,
            'seconds': (self._time_back(s) if after is None else self._ways_home(s)['on'])}))
        if after is not None:
            self._flying_out = self.index
            out.events.append(f'{why}: on to the end of this leg, then back the way it came, '
                              f'{len(way)} leg(s) and {length:.0f} m, to land at the takeoff '
                              'point')
            return
        self._enter(Phase.RUNNING, s, out, f'{why}: back the way it came, {len(way)} leg(s) '
                                           f'and {length:.0f} m, to land at the takeoff point')
        self._next_skill(s, out)

    def _start_skill(self, s: VehicleState, out: Output) -> None:
        """Begin plan[index]: set the target, or hand over to landing."""
        assert self._target is not None
        skill = self.plan[self.index]
        self._skill_start = s.t
        self._asked_t = None
        self._gimbal_t = -math.inf
        self._retries = 0
        self._attitude = None
        self._still_since = None
        self._over_since = None
        self._answered = False
        self._answer = None
        out.events.append(f'skill {self.index + 1}/{len(self.plan)}: {describe(skill)}')
        # A photo next, or now: the camera subscribes while the drone gets there.
        # 下一个或当前动作是拍照：飞往视点期间相机就开始订阅。
        nxt = self.plan[self.index + 1] if self.index + 1 < len(self.plan) else None
        for photo in (skill, nxt):
            if isinstance(photo, TakePhoto):
                out.photo_soon = photo.gimbal_pitch is not None
                break
        cur = self._target
        if isinstance(skill, Takeoff):
            x, y, z = self.to_ned(0.0, 0.0, skill.altitude)
            self._target = Setpoint(x, y, z, cur.yaw)
        elif isinstance(skill, GoTo):
            x, y, z = self.to_ned(skill.north, skill.east, skill.altitude)
            self._target = Setpoint(x, y, z, _heading(skill, cur.yaw))
        elif isinstance(skill, ReturnHome):
            assert self._home is not None
            self._target = Setpoint(self._home.x, self._home.y, cur.z, cur.yaw)
        elif isinstance(skill, Land):
            self._target = cur              # stop where it was going first (_to_land)
        dist = math.dist((s.x, s.y, s.z), (self._target.x, self._target.y, self._target.z))
        self._leg_limit = self.config.leg_timeout + dist / self.config.max_speed
        self._test_left = -1.0
        if isinstance(skill, GoTo) and dist >= 2.0:
            self._legs += 1
            if self._legs == self.config.time_out_at_leg:
                self._test_left = dist / 2
        if isinstance(skill, Hover):
            self._leg_limit += skill.seconds
        elif isinstance(skill, Decide):
            self._leg_limit += self.config.decide_timeout

    def _unmeasured(self) -> bool:
        """
        Whether the next skill would leave the takeoff point on a drain not measured yet.

        Until this flight has measured its own (battery_measure), the budget goes by a
        guess, and what the way home costs is only known afterwards: turned back then, a
        drone with 25 short legs behind it, each of which turns about on the way back, came
        down with 14% (the owner's reviewer, 2026-12-24). So it waits where it took off to,
        turning, photographing and scanning there as planned. The wait ends with the 20 s
        of samples, or where they stop, with the way home (ChargeReading.lost).
        """
        if self._backing_out or not self.flown or self.index + 1 >= len(self.plan):
            return False
        leg = self.plan[self.index + 1]
        return (isinstance(leg, GoTo) and not self._reading.timed()
                and math.dist((leg.north, leg.east, leg.altitude), self.flown[0])
                >= self.config.tolerance)

    def _next_skill(self, s: VehicleState, out: Output) -> None:
        if self._unmeasured():
            self._measuring, self._leg_limit, self._asked_t = True, math.inf, None
            out.events.append('waiting here until the drain of the battery is measured')
            return
        self._measuring = False
        self.index += 1
        if self.index < len(self.plan):
            self._start_skill(s, out)
        else:   # check_plan guarantees a terminal skill, but be safe
            self._enter(Phase.LAND, s, out, 'plan complete')

    def _arrived(self, s: VehicleState) -> bool:
        t, c = self._target, self._carrot
        assert t is not None and c is not None
        return ((c.x, c.y, c.z) == (t.x, t.y, t.z)
                and math.dist((s.x, s.y, s.z), (t.x, t.y, t.z)) < self.config.tolerance
                and abs(_wrap(s.heading - t.yaw)) < self.config.yaw_tolerance)

    def _to_land(self, s: VehicleState, why: str) -> Optional[str]:
        """
        Return why PX4 may now land the vehicle here, or None while it must still stop.

        Over the landing point and stopped (brake_speed), or still moving there
        brake_timeout after first getting there. PX4's land mode keeps the
        vehicle's momentum (_brake): in Gazebo the owner's scene came back above
        the takeoff point at 3 m/s on a level leg, was landed at once, and touched
        down 2.1 m on, 1.9 m from a tree beside the driveway's open column
        (margin 3 m). Flights whose last leg came down the column landed within
        0.2 m.
        """
        if not self._arrived(s):
            return None
        if self._over_since is None:
            self._over_since = s.t
        if s.speed < self.config.brake_speed:
            return why
        if s.t - self._over_since > self.config.brake_timeout:
            return f'{why}, still {s.speed:.1f} m/s after {self.config.brake_timeout:.0f} s'
        return None

    def _move_carrot(self, s: VehicleState) -> None:
        """Move the setpoint sent towards the target, at max_speed or the emergency's; turn it."""
        t, c = self._target, self._carrot
        assert t is not None and c is not None
        dt = 0.0 if self._last_t is None else min(max(s.t - self._last_t, 0.0), 0.2)
        d = math.dist((c.x, c.y, c.z), (t.x, t.y, t.z))
        step = (self._speed if self.phase == Phase.EMERGENCY else self.config.max_speed) * dt
        most = self.config.turn_rate * dt
        yaw = _wrap(c.yaw + max(-most, min(most, _wrap(t.yaw - c.yaw))))
        if d <= step or d < 1e-6:
            self._carrot = replace(t, yaw=yaw)
        else:
            k = step / d
            self._carrot = Setpoint(c.x + k * (t.x - c.x), c.y + k * (t.y - c.y),
                                    c.z + k * (t.z - c.z), yaw)

    # -- main loop ----------------------------------------------------------

    def step(self, s: VehicleState) -> Output:
        """Take the vehicle's state; return what to send, and what else to do, this tick."""
        out = self._step(s)
        if self.emergency is not None:
            self._after_emergency(out)
            self.board.ask = self.emergency.ask(self._clock)
        elif self.phase not in FLYING_PHASES:
            self.board.ask = None
        elif s.connected and s.position_valid:
            self.board.ask = Ask(self._clock, self.plan_position(s))
        return out

    # -- a sudden battery drop --------------------------------------------------------------

    def _watch_charge(self, at: float, charge: float, new: bool, out: Output) -> bool:
        """Hold a new sample of the flight, and the time without one, to SuddenDrop."""
        drop = self.drop
        if drop.confirmed is not None:
            return True              # told before, and not acted on yet (state lost, a brake)
        before = drop.suspect
        if new:
            drop.take(at, charge)
        drop.tick(self._clock)
        if drop.confirmed is not None:
            out.records.append(('drop', {'what': 'confirmed', 'at': drop.confirmed}))
        elif drop.suspect != before:
            what = 'cleared' if drop.suspect is None else 'suspect'
            out.records.append(('drop', {'what': what, 'at': at, 'line':
                                         drop.suspect[1] if drop.suspect else before[1]}))
            out.events.append(f'battery: {drop.why}; the next reading settles it'
                              if drop.suspect else
                              f'battery: {100 * charge:.1f}%, no sudden drop after all')
        return drop.confirmed is not None

    def _sudden_drop(self, s: VehicleState, out: Output) -> None:
        """
        Leave the plan, whatever it was at, for the emergency (4.5, row 2): hold here.

        What was flown of the leg it was on is on the way back; what was not is not.
        """
        assert self._target is not None
        here = self.plan_position(s)
        skill = self.plan[self.index]
        # Where it stops to land (_to_land), from when it first got there: it may slide on.
        reached = self.phase == Phase.RUNNING and (
            self._arrived(s) or self._over_since is not None)
        if reached and isinstance(skill, GoTo):
            self.flown.append((skill.north, skill.east, skill.altitude))
        elif reached and isinstance(skill, Takeoff):
            self.flown.append((self.start[0], self.start[1], skill.altitude))
        elif reached and isinstance(skill, ReturnHome):
            self.flown.append((self.start[0], self.start[1], self.flown[-1][2]))
        trail = self._trail_home(here, skill, reached)
        why = f'a sudden battery drop: {self.drop.why}'
        self.failure = why if self.failure is None else f'{why}; before that: {self.failure}'
        self._target = self._carrot = self._stop_here(s)
        self._enter(Phase.EMERGENCY, s, out, f'{why}; stopping here, "{describe(skill)}" and all '
                                             'that was planned is given up')
        self.emergency = Emergency(self.board, tuple(trail), here, s.t)
        out.records.append(('drop', {'what': 'stopping', 'position': here, 'trail': trail,
                                     'skill': self.index + 1, 'homebound': self._homebound,
                                     'backing_out': self._backing_out}))

    def _trail_home(self, here: Tuple[float, float, float], skill: Skill, reached: bool
                    ) -> List[Tuple[float, float, float]]:
        """
        Return the points to go back through from here, to above the takeoff point (4.4).

        The last point reached and the way back from it (_way_back). Where the leg the
        drone is on goes back along that way, the points of it already passed again are
        left out: told by the leg it is, from that point on along the trail in order,
        never by what lies near, or crosses it, or would be shorter.
        """
        if not self.flown:
            return []                # still over the takeoff point, going up
        tol = self.config.tolerance
        last = self.flown[-1]
        if math.hypot(last[0] - self.start[0], last[1] - self.start[1]) < tol:
            if math.dist(here, last) < tol:
                return []            # standing over it: it lands from there, as the plan would
            if isinstance(skill, TERMINAL):
                return [last]        # stopping over it to land, and slid on: back to it only
        way = self._way_back()
        goal = None
        if self.phase == Phase.RUNNING and not reached:
            if isinstance(skill, GoTo):
                goal = (skill.north, skill.east, skill.altitude)
            elif isinstance(skill, ReturnHome):
                goal = (self.start[0], self.start[1], last[2])
        if goal is None or math.dist(goal, last) < 1e-6:
            return [last] + way
        length = math.dist(last, goal)
        u = [(goal[k] - last[k]) / length for k in range(3)]
        done = sum((here[k] - last[k]) * u[k] for k in range(3))
        behind = 0.0
        for i, p in enumerate(way):
            along = sum((p[k] - last[k]) * u[k] for k in range(3))
            off = math.dist(p, [last[k] + along * u[k] for k in range(3)])
            if along <= behind or off > (tol if math.dist(p, goal) < tol else FLOWN_TOLERANCE):
                break                # the way back turns off here: the leg is new ground
            if along >= done:
                return way[i:]
            behind = along
        return [last] + way

    def _fly_emergency(self, s: VehicleState, out: Output) -> None:
        """Do what the emergency says this tick: its setpoint, and PX4's landing or not."""
        e = self.emergency
        assert e is not None and self._target is not None and self._home is not None
        assert self._carrot is not None
        if s.connected and s.position_valid:
            self._at = self.plan_position(s)
        move: Move = e.step(s.t, self._clock, self._at, s.speed)
        if move.land and self.phase == Phase.EMERGENCY:
            self._enter(Phase.LAND, s, out, 'the emergency asks PX4 to land')
        elif not move.land and self.phase == Phase.LAND:
            self._enter(Phase.EMERGENCY, s, out, 'PX4 is no longer asked to land')
        x, y, z = self.to_ned(*move.to)
        yaw = self._target.yaw
        if move.hold:
            yaw = self._carrot.yaw          # as far as it has turned
        elif move.face is not None:
            yaw = math.atan2(move.face[1], move.face[0])
        self._target = Setpoint(x, y, z, yaw)
        self._speed = move.speed
        if move.hold:
            self._carrot = self._target

    def _after_emergency(self, out: Output) -> None:
        """Tell the emergency how the flight went on without it, and pass on what it said."""
        e = self.emergency
        assert e is not None
        if self.phase == Phase.ABORTED and e.state != State.LANDING:
            e.end(State.TAKEN_OVER, self.failure or '')
        elif self.phase == Phase.ABORTED:
            e.end(State.TAKEN_OVER, f'while PX4 was landing it: {self.failure}')
        elif self.phase == Phase.BRAKE or (self.phase == Phase.LAND and not e.asking
                                           and e.state != State.LANDING):
            e.end(State.TAKEN_OVER, "by the mission's own check in flight")
        elif self._landing_since is not None and not e.over:
            e.end(State.LANDING, 'PX4 is landing')
        out.events += e.events
        out.records += [('emergency', n) for n in e.notes]
        e.events, e.notes = [], []

    def _step(self, s: VehicleState) -> Output:
        out = Output()
        cfg = self.config
        self._clock = s.t        # the link's clock, waits and all: the battery's (charge)
        gap = 0.0           # PX4 heard again, this step, after this long without
        if s.connected and s.position_valid:
            if self._lost_since is not None:
                gap = s.t - self._lost_since
                if self.phase in FLYING_PHASES:
                    # Heard again while holding for it (below): the wait is taken off
                    # the mission's clock, so that no leg, photo or decision times
                    # out for it. Not once gone to land: times kept since would lie
                    # ahead.
                    self._waited += gap
            self._lost_since = None
        elif self._lost_since is None:
            self._lost_since = s.t
        lost_for = 0.0 if self._lost_since is None else s.t - self._lost_since
        s = replace(s, t=s.t - self._waited)       # the mission's clock from here
        if self._phase_start is None:
            self._phase_start = s.t
        if gap >= cfg.contact_grace and self.phase in FLYING_PHASES + (Phase.LAND,):
            out.events.append(f'vehicle state back after {gap:.1f} s')
            if self.phase == Phase.LAND and self._landing_since is None:
                # Gone to land while PX4 was silent: the land commands may reach it
                # only now (in Gazebo it was paused), so its time to switch starts
                # now. Once, heard again after 40 s, it was given up on at once.
                self._phase_start = s.t
        holding = False
        # The sample: each charge the link received, once, by when it received it
        # (VehicleState.battery_t). Not once the drone has flown and is disarmed:
        # PX4's simulated battery is full again then, and what the drone came down
        # with is what is reported.
        if s.armed:
            self._armed_t = self._clock
        at = self._clock if math.isnan(s.battery_t) else s.battery_t
        flying = self.phase in FLYING_PHASES and s.armed
        new = False
        if not math.isnan(s.battery) and (s.armed or self._armed_t == -math.inf):
            # The rate: between the samples received flying.
            new = self._reading.take(at, s.battery, flying)
        # While PX4 is not heard it is told on time as well, and acted on once it is heard.
        unheard = self.phase in FLYING_PHASES and not s.connected
        dropped = ((flying or unheard) and self.emergency is None
                   and self._watch_charge(at, s.battery, new, out))

        # Safety checks while we are the one flying. 飞行中的安全检查。
        if self.phase in FLYING_PHASES:
            # Lost contact first: without fresh messages, armed/offboard read as
            # False and must not be taken for a disarm or a pilot takeover.
            # 先判断是否失去通信：收不到消息时“已解锁”“offboard”都读作 False，
            # 不能当成上锁或遥控接管。
            wait = cfg.lost_wait if not s.connected else cfg.contact_grace
            if self._lost_since is not None and lost_for < wait:
                holding = True       # keep streaming the last setpoint, wait
            elif self._lost_since is not None:
                # Cannot brake without a position: let PX4 land where it is.
                # 没有位置就无法刹车：直接让 PX4 原地降落。
                self.failure = self.failure or f'lost vehicle state for {lost_for:.1f} s'
                self._enter(Phase.LAND, s, out, 'lost vehicle state')
            elif not s.armed:
                self._abort(s, out, 'vehicle disarmed')
            elif not s.offboard:
                # A pilot or a PX4 failsafe switched modes: never fight it.
                # 遥控接管或 PX4 失效保护切换了模式：不要抢回控制权。
                self._abort(s, out, 'left offboard mode, PX4 or pilot in control')
            elif self.phase == Phase.BRAKE and (self._ends_by_check or not dropped):
                pass
            elif s.resets_missed > self._missed_at_home:
                self._ends_by_check = True
                self._brake(s, out, 'PX4 reset its position estimate in a way that could not '
                                    'be followed: the plan and the map no longer line up')
            elif self._land_requested:
                self._ends_by_check = True
                self._brake(s, out, 'land requested')
            elif self.phase == Phase.EMERGENCY:
                pass            # none of the plan's own reasons counts any more
            elif dropped:
                self._sudden_drop(s, out)      # before the budget, though it be due too
            elif self._battery_short(s):
                self._low_battery(s, out)
            elif self._battery_lost(s):
                self._low_battery(s, out, self._battery_lost(s))
            elif self.phase == Phase.RUNNING and (s.t - self._skill_start > self._leg_limit
                                                  or self._test_due(s)):
                self._time_out(s, out)
        elif self._land_requested and self.phase in (
                Phase.WAIT_READY, Phase.PRESTREAM, Phase.ARMING):
            if s.armed:
                out.commands.append(Command.DISARM)
            self._abort(s, out, 'cancelled before takeoff')

        if self.phase == Phase.WAIT_READY:
            # PX4 runs its own checks when we ask it to arm. PX4 解锁时自己会做检查。
            ready = s.connected and s.position_valid and not s.armed and s.landed
            # No takeoff on a charge that is not known: nothing would be budgeted.
            if ready and self._reading.fresh(self._clock):
                if self.frame == 'local' and math.hypot(
                        s.x - self.start[0], s.y - self.start[1]) > 1.0:
                    self._abort(s, out, f'vehicle at ({s.x:.1f}, {s.y:.1f}) is not at the '
                                        f'start the plan was checked for {self.start}')
                    return out
                self._home = Setpoint(s.x, s.y, s.z, s.heading)
                self._missed_at_home = s.resets_missed
                self._target = self._carrot = self._home
                self._enter(Phase.PRESTREAM, s, out,
                            f'home at x={s.x:.1f} y={s.y:.1f} z={s.z:.1f}')
            elif self._elapsed(s) > cfg.ready_timeout:
                self._abort(s, out, 'no battery reading from PX4: no takeoff on a charge '
                                    'that is not known' if ready else
                            'vehicle not ready (need PX4 connected, landed, '
                            'disarmed, valid position)')

        elif self.phase == Phase.PRESTREAM:
            if self._elapsed(s) >= cfg.prestream_time:
                self._enter(Phase.ARMING, s, out)

        elif self.phase == Phase.ARMING:
            if s.armed and s.offboard:
                self._enter(Phase.RUNNING, s, out)
                self._start_skill(s, out)
            elif self._elapsed(s) > cfg.arm_timeout:
                if s.armed:
                    out.commands.append(Command.DISARM)
                hint = '' if s.preflight_ok else ', PX4 preflight checks failing'
                self._abort(s, out, f'could not arm in offboard mode{hint}')
            elif self._retry_due(s):
                if not s.offboard:
                    out.commands.append(Command.ENGAGE_OFFBOARD)
                if not s.armed:
                    out.commands.append(Command.ARM)

        elif holding:
            pass

        elif self.phase == Phase.RUNNING:
            self._run_skill(s, out)

        elif self.phase == Phase.HOLD:
            if self._elapsed(s) > cfg.handover_wait:
                self._back_out(s, out, f'nobody took over in {cfg.handover_wait:.0f} s')

        elif self.phase == Phase.BRAKE:
            if s.speed < cfg.brake_speed:
                self._enter(Phase.LAND, s, out, f'stopped, speed {s.speed:.1f} m/s')
            elif self._elapsed(s) > cfg.brake_timeout:
                self._enter(Phase.LAND, s, out, f'brake timed out at {s.speed:.1f} m/s')

        elif self.phase == Phase.EMERGENCY:
            self._fly_emergency(s, out)

        if self.phase == Phase.LAND:
            self._land(s, out, lost_for)

        # Keep streaming setpoints in every phase where offboard is (or will be)
        # active: without them PX4's offboard-loss failsafe trips. LAND streams
        # its own until PX4 switches (see _land).
        if self.phase in (Phase.PRESTREAM, Phase.ARMING) + FLYING_PHASES:
            if not holding:
                self._move_carrot(s)
            out.setpoint = self._carrot
        self._last_t = s.t
        return out

    def _land(self, s: VehicleState, out: Output, lost_for: float) -> None:
        """
        Ask PX4 to land until it is seen landing, then only watch.

        Until PX4 reports its land mode the vehicle is still ours (offboard):
        hold the last setpoint, so the switch does not trip PX4's offboard-loss
        failsafe, and repeat the land command. Any other mode, before or after,
        means a pilot or a PX4 failsafe took over: stop commanding at once.
        (Regression: a pilot switching to position mode during the landing was
        switched back to land mode every second, indefinitely.)
        PX4 进入降落模式之前飞机仍由我们控制：保持最后的设定点（以免切换时触发
        offboard 丢失保护），并重发降落指令。之前或之后出现任何其他模式，都说明
        遥控接管或 PX4 失效保护介入，立即停止发指令。（曾经在降落中遥控切到位置模式后，
        节点每秒把模式切回降落，没有尽头。）
        """
        cfg = self.config
        if not s.connected:
            # Without messages, armed and landed read as their defaults: they
            # say nothing. Keep asking PX4 to land, unless it already is: then
            # a mode change we cannot see may be a pilot taking over.
            # 收不到消息时“未解锁”“已落地”只是默认值，不能当真。PX4 尚未开始降落时继续
            # 发降落指令；已经在降落时不再发，因为看不到的模式切换可能是遥控接管。
            if lost_for > cfg.lost_timeout:
                self._abort(s, out, f'no word from PX4 for {lost_for:.0f} s while '
                                    f'landing; PX4 failsafe in charge')
            elif (self._landing_since is None and self._still_to_land(s, out)
                  and self._retry_due(s)):
                out.commands.append(Command.LAND)
            return
        if s.landing and self._landing_since is None:
            self._landing_since = s.t
            out.events.append('PX4 is landing')
        if not s.armed:
            if s.landed:
                self._enter(Phase.DONE, s, out, 'landed and disarmed')
            else:
                self._abort(s, out, 'disarmed before touchdown, PX4 or pilot in control')
        elif s.landing:
            if s.t - self._landing_since > cfg.land_timeout:
                self._abort(s, out, f'still landing after {cfg.land_timeout:.0f} s; '
                                    f'left to PX4')
        elif self._landing_since is not None:
            if s.landed:
                # A pilot often switches mode on the ground to disarm by hand.
                # 落地后遥控切模式再手动上锁是常见操作，算正常落地。
                self._enter(Phase.DONE, s, out, 'landed; mode changed before disarming')
            else:
                self._abort(s, out, 'left land mode, PX4 or pilot in control')
        elif not s.offboard:
            self._abort(s, out, 'left offboard mode before landing started, '
                                'PX4 or pilot in control')
        elif self._elapsed(s) > cfg.land_confirm_timeout:
            self._abort(s, out, f'PX4 did not start landing within '
                                f'{cfg.land_confirm_timeout:.0f} s; its failsafe decides')
        elif self._still_to_land(s, out):
            out.setpoint = self._carrot
            if self._retry_due(s):
                out.commands.append(Command.LAND)

    def _still_to_land(self, s: VehicleState, out: Output) -> bool:
        """
        Tell whether PX4 is still to be asked to land: an emergency may take the asking back.

        What was found since is looked at only here, once _land knows that the vehicle is
        still the mission's (4.5, row 23 before any other). (Regression: a finding on the
        tick a pilot took over went first, and one more setpoint was sent.)
        """
        if self.emergency is not None and self.emergency.asking:
            self._fly_emergency(s, out)
        return self.phase == Phase.LAND

    def _gimbal_at(self, s: VehicleState, pitch_deg: float) -> bool:
        """Whether the gimbal is measured within tolerance of pitch_deg."""
        return (not math.isnan(s.gimbal_pitch)
                and abs(math.degrees(s.gimbal_pitch) - pitch_deg) <= self.config.gimbal_tolerance)

    def _settled(self, s: VehicleState, strict: bool) -> bool:
        """Close to the viewpoint and still for a moment; for scans, very still and longer."""
        cfg = self.config
        t = self._target
        assert t is not None
        if strict:
            still = (self._arrived(s) and s.speed < cfg.scan_settle_speed
                     and abs(_wrap(s.heading - t.yaw)) < cfg.scan_yaw_tolerance)
            wait = cfg.scan_settle_time
        else:
            still = (self._arrived(s) and s.speed < cfg.photo_settle_speed
                     and math.dist((s.x, s.y, s.z), (t.x, t.y, t.z)) < cfg.photo_tolerance)
            wait = cfg.photo_settle_time
        if not still:
            self._still_since = None
            return False
        if self._still_since is None:
            self._still_since = s.t
        return s.t - self._still_since >= wait

    def _apply_decision(self, label: str, s: VehicleState, out: Output) -> None:
        """Insert the skills from decide_done() after the current one, if they pass the check."""
        skills, limits, why = self._answer
        n = len(self.decisions) + 1
        if n == self.config.hold_at_decision:
            self.decisions.append((label, False, ['held for a test']))
            self._hold(s, out, f'decide "{label}": held for a test (decision {n}, '
                               'MissionConfig.hold_at_decision)')
            return
        if not skills:
            self.decisions.append((label, False, [why or 'nothing to add']))
            out.events.append(f'decide "{label}": nothing added' + (f' ({why})' if why else ''))
            return
        assert self._target is not None
        here = self.hold_position(s)
        # Skills that already end the mission (return home / land) replace what
        # was left; others are inserted before it. Either way the whole rest
        # must pass the check from here, or nothing changes.
        # 以返航或降落结尾的技能替换剩余计划，否则插在剩余计划之前；都必须从当前位置通过检查。
        if isinstance(skills[-1], TERMINAL):
            rest = list(skills)
        else:
            rest = list(skills) + self.plan[self.index + 1:]
        new_limits = limits if limits is not None else self.limits
        check = check_plan(rest, new_limits, self.start, initial=here, flown=self.flown)
        if not check.ok:
            self.decisions.append((label, False, check.errors))
            why = '; '.join(check.errors[:3])
            # The old plan was checked on an older map. With new limits, what is
            # left of it must pass on them too, or it is no way out either: on
            # row_end at 10 m both had the same leg, now within the margin of a
            # corner seen since, and the old one flew it. 旧计划是按旧地图检查的；
            # 有新约束时，剩下的旧计划也要按新约束通过，否则同样不能飞。
            old = self.plan[self.index + 1:]
            if limits is not None and old:
                again = check_plan(old, new_limits, self.start, initial=here,
                                   flown=self.flown)
                if not again.ok:
                    self._hold(s, out, f'decide "{label}": rejected by the check, and the rest '
                                       f'of the plan fails it on the latest map too: '
                                       f'{"; ".join(again.errors[:2])}; first: {why}')
                    return
                self.limits = new_limits
            out.events.append(f'decide "{label}": rejected by the check, going on with the '
                              f'plan: {why}')
            return
        self.plan = self.plan[:self.index + 1] + rest
        self.limits = new_limits
        self.decisions.append((label, True, []))
        out.events.append(f'decide "{label}": {len(skills)} skill(s) added, '
                          f'plan now {len(self.plan)} skills')

    def _run_skill(self, s: VehicleState, out: Output) -> None:
        skill = self.plan[self.index]
        cfg = self.config
        if self._measuring:
            if not self._unmeasured():
                self._next_skill(s, out)
        elif isinstance(skill, (Takeoff, GoTo)):
            if self._arrived(s):
                self.flown.append((skill.north, skill.east, skill.altitude)
                                  if isinstance(skill, GoTo)
                                  else (self.start[0], self.start[1], skill.altitude))
                self._next_skill(s, out)
        elif isinstance(skill, (ReturnHome, Land)):
            why = self._to_land(s, 'back home' if isinstance(skill, ReturnHome)
                                else 'plan complete')
            if why is not None:
                self._enter(Phase.LAND, s, out, why)
        elif isinstance(skill, Hover):
            if s.t - self._skill_start >= skill.seconds:
                self._next_skill(s, out)
        elif isinstance(skill, (TakePhoto, Scan)):
            kind, log = (('photo', self.photos) if isinstance(skill, TakePhoto)
                         else ('scan', self.scans))
            gimbal = getattr(skill, 'gimbal_pitch', None)
            if self._asked_t is None and gimbal is not None and not self._gimbal_at(s, gimbal):
                if s.t - self._gimbal_t >= cfg.gimbal_retry:
                    self._gimbal_t = s.t
                    out.gimbal = gimbal
                if self._arrived(s) and s.t - self._skill_start > cfg.gimbal_timeout:
                    log.append((skill.label, False))
                    seen = ('no report' if math.isnan(s.gimbal_pitch)
                            else f'{math.degrees(s.gimbal_pitch):.0f} deg')
                    out.events.append(f'photo "{skill.label}": the gimbal is not at {gimbal:.0f} '
                                      f'deg after {cfg.gimbal_timeout:g} s ({seen}), continuing')
                    self._next_skill(s, out)
            elif self._asked_t is None:
                if self._settled(s, kind == 'scan' or getattr(skill, 'steady', False)):
                    self._asked_t = s.t
                    setattr(out, kind, skill.label)
                    out.photo_gimbal = gimbal is not None
                    self._attitude = ((s.gimbal_pitch, s.gimbal_roll) if gimbal is not None
                                      else None)
                    out.photo_attitude = self._attitude
                elif (kind == 'scan' and self._arrived(s)
                      and s.t - self._skill_start > cfg.scan_settle_timeout):
                    # Hovering never quite still enough (it bobs at about the
                    # threshold): scan anyway rather than time out and land.
                    # 悬停一直达不到完全静止（上下晃动正好在门限附近）：照样扫描，
                    # 不要等到超时降落。
                    out.events.append(f'scan "{skill.label}": not still after '
                                      f'{cfg.scan_settle_timeout:g} s, scanning anyway')
                    self._asked_t = s.t
                    out.scan = skill.label
            elif self._answered:
                log.append((skill.label, bool(self._answer)))
                if not self._answer:
                    out.events.append(f'{kind} "{skill.label}" failed, continuing')
                self._next_skill(s, out)
            elif (kind == 'photo' and s.t - self._asked_t > cfg.photo_timeout
                  and self._retries < cfg.photo_retries):
                self._retries += 1
                self._asked_t = s.t
                setattr(out, kind, skill.label)
                out.photo_gimbal = gimbal is not None
                # In close_neighbours 4 of 12 photos asked again had the gimbal's report
                # late by then, and their poses no pitch: none could be judged.
                # close_neighbours 中再次请求的 4 张照片那时云台报告已过时，位姿没有俯仰角，
                # 一张也没法判断。
                out.photo_attitude = self._attitude
                out.events.append(f'photo "{skill.label}": no frame in '
                                  f'{cfg.photo_timeout:g} s, asking again')
            elif s.t - self._asked_t > cfg.photo_timeout:
                log.append((skill.label, False))
                out.events.append(f'{kind} "{skill.label}" timed out, continuing')
                self._next_skill(s, out)
        elif isinstance(skill, Decide):
            if self._asked_t is None:
                if s.speed < cfg.settle_speed and self._arrived(s):
                    self._asked_t = s.t
                    out.decide = skill.label
            elif self._answered:
                self._apply_decision(skill.label, s, out)
                if self.phase == Phase.RUNNING:      # not holding for the pilot
                    self._next_skill(s, out)
            elif s.t - self._asked_t > cfg.decide_timeout:
                self.decisions.append((skill.label, False, ['timed out']))
                out.events.append(f'decide "{skill.label}" timed out, going on with the plan')
                self._next_skill(s, out)
        elif isinstance(skill, Land):   # handled in _start_skill, kept for safety
            self._enter(Phase.LAND, s, out, 'plan complete')
