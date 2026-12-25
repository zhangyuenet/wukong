# Copyright 2026 Yue Zhang
# SPDX-License-Identifier: Apache-2.0
"""Unit tests for the mission state machine, using a crude simulated vehicle."""

from dataclasses import replace
import math

import pytest
from test_battery import expected
from wukong_flight.battery import ChargeReading
from wukong_flight.mission import (Command, FLYING_PHASES, Mission, MissionConfig, Phase,
                                   PlanRejected, VehicleState, waypoint_plan,
                                   waypoints_from_flat)
from wukong_flight.skills import (Decide, GoTo, Hover, Land, Limits, ReturnHome, Scan,
                                  Takeoff, TakePhoto)

DT = 0.05


class FakeVehicle:
    """Just enough PX4 behaviour: arm/offboard on command, chase setpoints at 20 m/s."""

    def __init__(self) -> None:
        self.s = VehicleState(t=0.0, connected=True, position_valid=True,
                              preflight_ok=True, heading=0.3, battery=1.0)
        self.commands = []
        self.setpoints = []
        self.offboard_allowed = True
        self.land_allowed = True       # False: PX4 refuses the land mode
        self.drop_land = 0             # this many LAND commands get lost on the way
        self.descent = 1.0             # m per tick in land mode
        self.auto_disarm = True        # PX4 disarms on touchdown (COM_DISARM_LAND)

    def apply(self, out) -> None:
        s = self.s
        for c in out.commands:
            self.commands.append(c)
            if c == Command.ENGAGE_OFFBOARD and self.offboard_allowed:
                s = replace(s, offboard=True)
            elif c == Command.ARM:
                s = replace(s, armed=True)
            elif c == Command.DISARM:
                s = replace(s, armed=False)
            elif c == Command.LAND and self.drop_land > 0:
                self.drop_land -= 1
            elif c == Command.LAND and self.land_allowed:
                s = replace(s, offboard=False, landing=True)
        if out.setpoint is not None:
            self.setpoints.append(out.setpoint)
        if out.setpoint is not None and s.offboard and s.armed:
            sp = out.setpoint
            d = math.dist((s.x, s.y, s.z), (sp.x, sp.y, sp.z))
            k = min(1.0, 1.0 / d) if d > 0 else 0.0
            s = replace(s, x=s.x + k * (sp.x - s.x), y=s.y + k * (sp.y - s.y),
                        z=s.z + k * (sp.z - s.z), heading=sp.yaw, landed=False,
                        speed=k * d / DT)
        else:
            s = replace(s, speed=0.0)
        if s.landing and s.armed and not s.landed:
            s = replace(s, z=min(0.0, s.z + self.descent))
            if s.z >= 0.0:
                s = replace(s, landed=True)
                if self.auto_disarm:
                    s = replace(s, armed=False, landing=False)
        self.s = replace(s, t=s.t + DT)


class SlowVehicle(FakeVehicle):
    """
    As slow as the drone simulated in Gazebo, or slower: a budget it holds with is one.

    0.8 s behind the setpoint, 5 m/s level, 3 up and 1.5 down; the heading 0.3 s behind the
    one sent; PX4's landing at 0.4 m/s. FakeVehicle flies at 20 m/s and turns at once, and
    hid what a turn takes of the way home (the owner's reviewer, 2026-12-24).
    """

    def __init__(self) -> None:
        super().__init__()
        self.descent = 0.4 * DT

    def apply(self, out) -> None:
        was, sp = self.s, out.setpoint
        super().apply(out)
        if sp is None or was.landing or not (was.offboard and was.armed and self.s.offboard):
            return
        vx, vy, vz = (sp.x - was.x) / 0.8, (sp.y - was.y) / 0.8, (sp.z - was.z) / 0.8
        k = min(1.0, 5.0 / max(math.hypot(vx, vy), 1e-9))
        vx, vy, vz = k * vx, k * vy, min(max(vz, -3.0), 1.5)
        turn = math.remainder(sp.yaw - was.heading, math.tau) / 0.3
        self.s = replace(self.s, x=was.x + vx * DT, y=was.y + vy * DT, z=was.z + vz * DT,
                         heading=math.remainder(was.heading + turn * DT, math.tau),
                         speed=math.sqrt(vx * vx + vy * vy + vz * vz))


def run(mission, vehicle, max_ticks=20000, on_tick=None, on_photo=None, events=None):
    phases = [mission.phase]
    for i in range(max_ticks):
        if on_tick:
            on_tick(i, mission, vehicle)
        out = mission.step(vehicle.s)
        if events is not None:
            events.extend((vehicle.s.t, e) for e in out.events)
        if phases[-1] != mission.phase:
            phases.append(mission.phase)
        if out.photo is not None and on_photo is not None:
            on_photo(out.photo, mission, vehicle)
        vehicle.apply(out)
        if mission.finished:
            break
    return phases


def square():
    return waypoint_plan(5, ((10, 0, 5), (10, 10, 8)), 0.5)


def test_full_mission():
    m = Mission(square())
    v = FakeVehicle()
    phases = run(m, v)
    assert m.phase == Phase.DONE and m.failure is None
    assert phases == [Phase.WAIT_READY, Phase.PRESTREAM, Phase.ARMING, Phase.RUNNING,
                      Phase.LAND, Phase.DONE]
    assert Command.LAND in v.commands
    assert m.index == len(m.plan) - 1


def test_bad_plan_is_rejected_before_anything_flies():
    with pytest.raises(PlanRejected) as e:
        Mission([GoTo(1, 1, 5), Land()])
    assert 'first skill must be takeoff' in str(e.value)


def test_targets_are_relative_to_home_and_keep_heading():
    m = Mission([Takeoff(5), GoTo(3, 4, 6), Land()])
    v = FakeVehicle()
    v.s = replace(v.s, x=100.0, y=-50.0, z=-0.2)
    run(m, v)
    assert m.phase == Phase.DONE
    sp = v.setpoints[-1]                       # the last setpoint: at the waypoint
    assert (sp.x, sp.y) == pytest.approx((103.0, -46.0))
    assert sp.z == pytest.approx(-6.2)          # 6 m above home, NED z is down
    assert sp.yaw == pytest.approx(0.3)         # no look_at: heading unchanged


def test_look_at_turns_towards_the_target():
    # From (0, 0) look at a point due east: yaw = +90 deg in NED.
    m = Mission([Takeoff(5), GoTo(0, 0, 5, look_at=(0, 10)), Land()])
    v = FakeVehicle()
    run(m, v)
    assert v.setpoints[-1].yaw == pytest.approx(math.pi / 2, abs=m.config.yaw_tolerance)


def test_the_heading_sent_never_turns_faster_than_turn_rate():
    """
    A turn takes its torque from the lift, in every phase (20261224-031402, -040312).

    Told to turn about at once, the simulated drone sank 1 to 2 m; so on an ordinary leg,
    on the way back and in a brake alike.
    """
    plan = [Takeoff(5), GoTo(0, 0, 5, look_at=(10, 0)), GoTo(20, 0, 5, look_at=(0, 0)),
            GoTo(20, 20, 5, look_at=(20, 40)), GoTo(20, 20, 5, look_at=(20, 0)), ReturnHome()]
    for config in (MissionConfig(), MissionConfig(turn_rate=0.3),
                   MissionConfig(time_out_at_leg=2, handover_wait=2.0)):
        m, v = Mission(plan, config), FakeVehicle()
        run(m, v)
        yaws = [sp.yaw for sp in v.setpoints]
        turned = [abs(math.remainder(b - a, math.tau)) for a, b in zip(yaws, yaws[1:])]
        assert 0.0 < max(turned) <= config.turn_rate * DT + 1e-9
        assert v.s.landed
    # Out of turn_rate's way: as far as it is told to, by the shorter side.
    assert sum(turned) > math.pi


@pytest.mark.parametrize('stop', ['landing asked for', 'a sudden drop'])
def test_a_stop_amid_a_turn_holds_the_heading_sent_not_the_one_the_drone_has(stop):
    """
    The drone is behind the heading sent: 12 to 21 degrees at a stop in Gazebo (20261224).

    Held at the heading it has, the setpoint would jump back by that at the stop, and have
    the drone turn against its own turn. It comes to rest at the last one sent.
    """
    plan = [Takeoff(5), Hover(20), GoTo(20, 0, 5, look_at=(0, 0)), ReturnHome()]
    m, v, stopped, fell = Mission(plan), SlowVehicle(), [], []

    def tick(i, mission, vehicle):
        s = vehicle.s
        turned = math.degrees(abs(math.remainder(s.heading - 0.3, math.tau)))
        if stop == 'a sudden drop' and turned > 15.0:
            fell.append(s.t)                         # told a second or two later, amid the turn
        vehicle.s = replace(s, battery=0.7 if fell else 1.0,
                            battery_t=float(math.floor(s.t + 1e-9)))
        if stop == 'landing asked for' and turned > 60.0 and not stopped:
            mission.request_land()
        if mission.phase in (Phase.BRAKE, Phase.EMERGENCY):
            stopped.append((s.heading, vehicle.setpoints[-1].yaw))
    run(m, v, on_tick=tick, max_ticks=560)
    k = next(i for i, sp in enumerate(v.setpoints) if sp.yaw == stopped[0][1])
    before = v.setpoints[k - 1].yaw
    assert abs(math.remainder(stopped[0][1] - before, math.tau)) <= m.config.turn_rate * DT + 1e-9
    behind = math.degrees(abs(math.remainder(stopped[0][0] - stopped[0][1], math.tau)))
    assert 8.0 < behind < 25.0                      # there, a step or two into the stop
    held = stopped[:15]                             # a brake is over sooner: no wind here
    assert len({sent for _, sent in held}) == 1 and len(held) == (15 if fell else 1)
    away = [abs(math.remainder(has - sent, math.tau)) for has, sent in held]
    assert away == sorted(away, reverse=True) and (not fell or math.degrees(away[-1]) < 2.0)


def test_setpoint_moves_at_max_speed():
    m = Mission([Takeoff(5), GoTo(30, 0, 5), Land()], MissionConfig(max_speed=2.0))
    v = FakeVehicle()
    run(m, v)
    steps = [math.dist((a.x, a.y, a.z), (b.x, b.y, b.z))
             for a, b in zip(v.setpoints, v.setpoints[1:])]
    assert max(steps) <= 2.0 * DT + 1e-9


def test_streams_setpoints_before_requesting_offboard():
    m = Mission(square())
    v = FakeVehicle()
    outs = []
    for _ in range(100):
        out = m.step(v.s)
        outs.append(out)
        if Command.ENGAGE_OFFBOARD in out.commands:
            break
        v.apply(out)
    streamed = [o for o in outs[:-1] if o.setpoint is not None]
    assert len(streamed) * DT >= 1.0 - 1e-9


def test_photo_waits_for_settle_and_continues_after_capture():
    m = Mission([Takeoff(5), GoTo(5, 0, 5, look_at=(15, 0)), TakePhoto('south gutter'),
                 ReturnHome()])
    v = FakeVehicle()
    taken = []

    def shoot(label, mission, vehicle):
        taken.append((label, vehicle.s.speed))
        mission.photo_done(True)
    run(m, v, on_photo=shoot)
    assert m.phase == Phase.DONE
    assert m.photos == [('south gutter', True)]
    assert taken[0][1] < MissionConfig().photo_settle_speed     # vehicle was still


def _photo_tick(hover):
    """
    First tick at which the photo is asked for, or None.

    hover(i) -> (metres above the setpoint, speed) is how the vehicle hangs
    about the viewpoint at tick i. 第 i 步时飞机在视点上方多高、速度多少。
    """
    m = Mission([Takeoff(5), GoTo(5, 0, 5, look_at=(15, 0)), TakePhoto('x'), ReturnHome()])
    v = FakeVehicle()
    for i in range(800):
        out = m.step(v.s)
        if out.photo:
            return i
        v.apply(out)
        if out.setpoint is not None and m.index >= 2:
            up, speed = hover(i)
            v.s = replace(v.s, z=out.setpoint.z - up, speed=speed)
    return None


def test_photo_waits_until_close_to_the_viewpoint():
    # Still braking after a descent: within the 0.5 m arrival tolerance, slow,
    # but 0.3 m high. 下降后还在刹车：在到达范围内、速度也低，但还高 0.3 米。
    assert _photo_tick(lambda i: (0.3, 0.05)) is None
    assert _photo_tick(lambda i: (0.3 if i < 600 else 0.1, 0.05)) is not None


def test_photo_waits_until_still_for_a_moment():
    cfg = MissionConfig()
    assert _photo_tick(lambda i: (0.0, 0.25)) is None            # slow, but not still
    tick = _photo_tick(lambda i: (0.0, 0.25 if i < 600 else 0.05))
    assert tick is not None and (tick - 600) * DT >= cfg.photo_settle_time - DT
    # A moment of movement starts the wait again. 中途动一下，重新计时。
    again = _photo_tick(lambda i: (0.0, 0.25 if i < 600 or i == 605 else 0.05))
    assert again is not None and again > tick


def _first_photo_tick(steady, heading_error, until=None):
    """Tick at which the photo is asked for, flying with a heading error (cleared at until)."""
    m = Mission([Takeoff(5), GoTo(5, 0, 5, look_at=(15, 0)), TakePhoto('x', steady=steady),
                 ReturnHome()])
    v = FakeVehicle()
    for i in range(3000):
        out = m.step(v.s)
        if out.photo:
            return i, out
        v.apply(out)
        err = heading_error if until is None or i < until else 0.0
        v.s = replace(v.s, heading=v.s.heading + err)
    return None, None


def test_steady_photo_waits_like_a_scan():
    # 3 degrees off: good enough for an ordinary photo, not for a steady one.
    # 偏 3 度：普通照片可以拍，需要稳定的照片要等。
    normal, _ = _first_photo_tick(False, math.radians(3))
    assert normal is not None
    assert _first_photo_tick(True, math.radians(3))[0] is None
    # Once on heading it still waits scan_settle_time before asking. 对准后仍需静止一段时间。
    steady, _ = _first_photo_tick(True, math.radians(3), until=normal + 10)
    cfg = MissionConfig()
    assert steady is not None and (steady - normal - 10) * DT >= cfg.scan_settle_time - DT


def test_photo_timeout_does_not_stop_the_mission():
    m = Mission([Takeoff(5), TakePhoto('nothing answers'), Land()],
                MissionConfig(photo_timeout=0.5))
    run(m, FakeVehicle())                         # nobody calls photo_done
    assert m.phase == Phase.DONE
    assert m.photos == [('nothing answers', False)]


def test_a_gimbal_photo_waits_for_the_gimbal_then_uses_its_camera():
    # The gimbal turns 10 degrees a tick once asked; the photo is asked for only
    # once it is measured at -80, and from the gimbal camera.
    # 云台收到指令后每步转 10 度；实测到 -80 度后才拍，并用云台相机。
    m = Mission([Takeoff(5), GoTo(5, 0, 5, look_at=(15, 0)),
                 TakePhoto('from above', gimbal_pitch=-80.0), ReturnHome()])
    v = FakeVehicle()
    v.s = replace(v.s, gimbal_pitch=0.0, gimbal_roll=0.0)
    asked, shots = [], []
    for _ in range(3000):
        out = m.step(v.s)
        if out.gimbal is not None:
            asked.append(out.gimbal)
        if out.photo is not None:
            shots.append((out.photo, out.photo_gimbal, math.degrees(v.s.gimbal_pitch)))
            m.photo_done(True)
        v.apply(out)
        if asked and v.s.gimbal_pitch > math.radians(-80):
            v.s = replace(v.s, gimbal_pitch=max(math.radians(-80),
                                                v.s.gimbal_pitch - math.radians(10)))
        if m.finished:
            break
    assert asked[0] == -80.0
    assert shots == [('from above', True, pytest.approx(-80.0))]
    assert m.photos == [('from above', True)] and m.phase == Phase.DONE


def test_a_gimbal_photo_asked_again_keeps_the_attitude_measured_at_its_first_asking():
    # close_neighbours in Gazebo: by the second asking the gimbal's report was late, and
    # the photo's pose had no pitch. 第二次请求时云台报告已过时，照片位姿没有俯仰角。
    m = Mission([Takeoff(5), TakePhoto('from above', gimbal_pitch=-80.0), Land()],
                MissionConfig(photo_timeout=0.5))
    v = FakeVehicle()
    v.s = replace(v.s, gimbal_pitch=math.radians(-80.0), gimbal_roll=math.radians(0.5))
    asked = []
    for _ in range(3000):
        out = m.step(v.s)
        if out.photo is not None:
            asked.append(out.photo_attitude)
            v.s = replace(v.s, gimbal_pitch=math.nan, gimbal_roll=math.nan)   # report late
            if len(asked) == 2:
                m.photo_done(True)
        v.apply(out)
        if m.finished:
            break
    assert len(asked) == 2 and asked[0] == asked[1] == pytest.approx(
        (math.radians(-80.0), math.radians(0.5)))
    assert m.photos == [('from above', True)]


def test_a_gimbal_already_there_is_not_turned_but_its_camera_still_takes_the_photo():
    # The node must then subscribe to the gimbal camera at the photo (Codex, PR 17).
    # 此时节点要在拍照时订阅云台相机。
    m = Mission([Takeoff(5), TakePhoto('level', gimbal_pitch=0.0), Land()])
    v = FakeVehicle()
    v.s = replace(v.s, gimbal_pitch=math.radians(0.5), gimbal_roll=0.0)
    turned, shots = [], []
    for _ in range(3000):
        out = m.step(v.s)
        turned += [out.gimbal] if out.gimbal is not None else []
        if out.photo is not None:
            shots.append(out.photo_gimbal)
            m.photo_done(True)
        v.apply(out)
        if m.finished:
            break
    assert turned == [] and shots == [True]
    assert m.photos == [('level', True)]


def test_a_gimbal_that_never_gets_there_fails_the_photo_not_the_mission():
    m = Mission([Takeoff(5), TakePhoto('from above', gimbal_pitch=-80.0), Land()],
                MissionConfig(gimbal_timeout=1.0))
    v = FakeVehicle()                              # no gimbal: its pitch stays NaN
    asked = []
    run(m, v, on_tick=lambda i, mission, vehicle: None,
        on_photo=lambda *a: asked.append(a))
    assert not asked
    assert m.photos == [('from above', False)] and m.phase == Phase.DONE


def test_return_home_flies_back_then_lands():
    m = Mission([Takeoff(5), GoTo(20, 0, 5), ReturnHome()])
    v = FakeVehicle()
    run(m, v)
    assert m.phase == Phase.DONE
    assert (v.s.x, v.s.y) == pytest.approx((0.0, 0.0), abs=0.5)


def _land_tick(plan, moving_ticks, config=None):
    """
    Fly plan; over its landing point, the vehicle reads 3 m/s for moving_ticks ticks.

    Return (tick of the first LAND command, tick it was first over the point, the mission).
    """
    m = Mission(plan, config or MissionConfig())
    v = FakeVehicle()
    seen = {}

    def tick(i, mission, vehicle):
        if mission.index == len(plan) - 1 and mission.phase == Phase.RUNNING:
            if mission._over_since is not None:
                seen.setdefault('over', i)
            if 'over' not in seen or i - seen['over'] < moving_ticks:
                vehicle.s = replace(vehicle.s, speed=3.0)     # momentum PX4 would keep
        if Command.LAND in vehicle.commands:
            seen.setdefault('land', i)
    run(m, v, on_tick=tick)
    return seen.get('land'), seen.get('over'), m


@pytest.mark.parametrize('last', [ReturnHome(), Land()])
def test_px4_lands_the_vehicle_only_once_it_has_stopped(last):
    # At 3 m/s over the takeoff point, PX4's land mode carried it 2.1 m on (Gazebo).
    land, over, m = _land_tick([Takeoff(5), GoTo(20, 0, 5), last], moving_ticks=40)
    assert m.phase == Phase.DONE
    assert land - over >= 39


@pytest.mark.parametrize('last', [ReturnHome(), Land()])
def test_a_vehicle_that_never_stops_is_landed_after_the_brake_timeout(last):
    land, over, m = _land_tick([Takeoff(5), GoTo(20, 0, 5), last], moving_ticks=10 ** 6,
                               config=MissionConfig(brake_timeout=1.0))
    assert m.phase == Phase.DONE
    assert 1.0 / DT <= land - over <= 1.0 / DT + 5


def test_hover_longer_than_leg_timeout_is_not_cut_short():
    m = Mission([Takeoff(5), Hover(40), Land()], MissionConfig(leg_timeout=5))
    phases = run(m, FakeVehicle())
    assert Phase.BRAKE not in phases and m.phase == Phase.DONE


def test_waits_while_airborne_or_armed():
    m = Mission(square())
    v = FakeVehicle()
    v.s = replace(v.s, armed=True, landed=False)
    for _ in range(20):
        v.apply(m.step(v.s))
    assert m.phase == Phase.WAIT_READY


def test_second_mission_starts_from_offboard_mode():
    # Regression: after a mission PX4 stays in offboard mode and reports
    # pre_flight_checks_pass=false until setpoints arrive again.
    plan = [Takeoff(5), GoTo(5, 0, 5), Land()]
    first = Mission(plan)
    v = FakeVehicle()
    run(first, v)
    assert first.phase == Phase.DONE
    v.s = replace(v.s, offboard=True, preflight_ok=False)
    second = Mission(plan)
    run(second, v)
    assert second.phase == Phase.DONE


def test_not_ready_times_out():
    m = Mission(square(), MissionConfig(ready_timeout=1.0))
    v = FakeVehicle()
    v.s = replace(v.s, connected=False, position_valid=False)
    run(m, v)
    assert m.phase == Phase.ABORTED


def test_arm_timeout_disarms():
    m = Mission(square(), MissionConfig(arm_timeout=1.0))
    v = FakeVehicle()
    v.offboard_allowed = False        # PX4 refuses offboard
    run(m, v)
    assert m.phase == Phase.ABORTED
    assert v.commands[-1] == Command.DISARM


def test_pilot_takeover_aborts_without_commands():
    m = Mission([Takeoff(5), GoTo(45, 0, 5), Land()])
    v = FakeVehicle()

    def takeover(i, mission, vehicle):
        if mission.index == 1 and mission.phase == Phase.RUNNING:
            vehicle.s = replace(vehicle.s, offboard=False)  # switched to position mode
    run(m, v, on_tick=takeover)
    assert m.phase == Phase.ABORTED
    assert Command.LAND not in v.commands


def _until(mission, vehicle, cond, max_ticks=5000):
    """Fly until cond(mission, vehicle) holds (checked before each step)."""
    for _ in range(max_ticks):
        if cond(mission, vehicle):
            return
        vehicle.apply(mission.step(vehicle.s))
    raise AssertionError('condition never met')


def _keep_stepping(mission, vehicle, seconds):
    """Step for this long whether or not the mission has finished; return all outputs."""
    outs = []
    for _ in range(int(round(seconds / DT))):
        out = mission.step(vehicle.s)
        outs.append((vehicle.s.t, out))
        vehicle.apply(out)
    return outs


def _commands(outs):
    return [c for _, o in outs for c in o.commands]


def test_pilot_takeover_while_landing_stops_commands():
    # Regression: after PX4 had started landing, a switch to position mode was
    # answered with LAND every second, still 600 s later.
    # 回归测试：PX4 开始降落后遥控切到位置模式，节点每秒重发降落，600 秒后仍在发。
    m = Mission([Takeoff(5), GoTo(10, 0, 5), Land()])
    v = FakeVehicle()
    v.descent = 0.05
    _until(m, v, lambda m, v: m.phase == Phase.LAND and v.s.landing)
    v.apply(m.step(v.s))                          # the mission sees PX4 landing
    v.s = replace(v.s, landing=False)             # pilot: position mode
    outs = _keep_stepping(m, v, 600.0)
    assert m.phase == Phase.ABORTED and 'pilot' in m.failure
    assert _commands(outs) == []
    assert all(o.setpoint is None for _, o in outs)


def test_pilot_takeover_before_px4_starts_landing():
    m = Mission([Takeoff(5), GoTo(10, 0, 5), Land()])
    v = FakeVehicle()
    v.land_allowed = False                        # PX4 has not switched yet
    _until(m, v, lambda m, v: m.phase == Phase.LAND)
    v.s = replace(v.s, offboard=False)            # pilot: position mode
    outs = _keep_stepping(m, v, 60.0)
    assert m.phase == Phase.ABORTED and 'pilot' in m.failure
    assert _commands(outs) == []


def test_px4_failsafe_mode_during_landing_is_not_overridden():
    # Position lost: PX4 switches to its own descend mode; asking for land
    # mode (which needs a position) would fight its failsafe.
    # 失去定位时 PX4 切到自己的下降模式；再请求需要位置的降落模式就是和失效保护对着干。
    m = Mission([Takeoff(5), GoTo(45, 0, 5), Land()])
    v = FakeVehicle()
    v.land_allowed = False
    _until(m, v, lambda m, v: m.index == 1 and v.s.x > 10)
    v.s = replace(v.s, position_valid=False)
    _until(m, v, lambda m, v: m.phase == Phase.LAND)    # after contact_grace
    v.s = replace(v.s, offboard=False)            # PX4 failsafe: descend mode
    outs = _keep_stepping(m, v, 30.0)
    assert m.phase == Phase.ABORTED and Command.LAND not in _commands(outs)


def test_land_command_lost_is_repeated_while_holding():
    m = Mission([Takeoff(5), GoTo(10, 0, 5), Land()])
    v = FakeVehicle()
    v.drop_land = 2
    run(m, v)
    assert m.phase == Phase.DONE and m.failure is None
    assert v.commands.count(Command.LAND) == 3
    assert (v.s.x, v.s.y) == pytest.approx((10.0, 0.0), abs=0.5)   # held, then landed


def test_px4_refusing_to_land_is_given_up_after_confirm_timeout():
    m = Mission([Takeoff(5), GoTo(10, 0, 5), Land()], MissionConfig(land_confirm_timeout=3.0))
    v = FakeVehicle()
    v.land_allowed = False
    _until(m, v, lambda m, v: m.phase == Phase.LAND)
    t0 = v.s.t
    outs = _keep_stepping(m, v, 10.0)
    assert m.phase == Phase.ABORTED and 'did not start landing' in m.failure
    # Holds the position and keeps asking until the timeout, then nothing at all.
    # 超时前保持位置并重发降落指令，超时后什么都不发。
    assert all(o.setpoint is not None for t, o in outs if t - t0 < 2.5)
    assert len(_commands([x for x in outs if x[0] - t0 < 2.5])) >= 2
    assert all(o.setpoint is None and not o.commands for t, o in outs if t - t0 > 3.5)


def test_silence_after_px4_started_landing_sends_nothing():
    m = Mission([Takeoff(5), GoTo(10, 0, 5), Land()])
    v = FakeVehicle()
    v.descent = 0.05
    _until(m, v, lambda m, v: m.phase == Phase.LAND and v.s.landing)
    v.apply(m.step(v.s))                          # the mission sees PX4 landing
    sent = []
    for _ in range(int(5.0 / DT)):                # 5 s without messages
        sent += m.step(VehicleState(t=v.s.t, connected=False, position_valid=False)).commands
        v.s = replace(v.s, t=v.s.t + DT)
    assert sent == [] and m.phase == Phase.LAND
    run(m, v)                                     # messages again: still landing
    assert m.phase == Phase.DONE and m.failure is None


def test_landing_that_never_ends_is_left_to_px4():
    m = Mission([Takeoff(5), GoTo(10, 0, 5), Land()], MissionConfig(land_timeout=5.0))
    v = FakeVehicle()
    v.descent = 0.0                               # stuck in land mode
    run(m, v)
    assert m.phase == Phase.ABORTED and 'still landing' in m.failure
    assert v.commands.count(Command.LAND) == 1


def test_mode_change_after_touchdown_counts_as_landed():
    m = Mission([Takeoff(5), Land()])
    v = FakeVehicle()
    v.auto_disarm = False
    _until(m, v, lambda m, v: m.phase == Phase.LAND and v.s.landing and v.s.landed)
    v.s = replace(v.s, landing=False)             # pilot: position mode, to disarm by hand
    outs = _keep_stepping(m, v, 5.0)
    assert m.phase == Phase.DONE and m.failure is None
    assert _commands(outs) == []


def test_disarm_in_the_air_while_landing_stops():
    m = Mission([Takeoff(5), Land()])
    v = FakeVehicle()
    v.descent = 0.05
    _until(m, v, lambda m, v: m.phase == Phase.LAND and v.s.landing)
    v.s = replace(v.s, armed=False, landing=False)    # kill switch
    outs = _keep_stepping(m, v, 5.0)
    assert m.phase == Phase.ABORTED and 'disarmed' in m.failure
    assert _commands(outs) == []


def test_lost_position_lands():
    m = Mission([Takeoff(5), GoTo(45, 0, 5), Land()])
    v = FakeVehicle()

    def lose(i, mission, vehicle):
        if mission.index == 1:
            vehicle.s = replace(vehicle.s, position_valid=False)
    phases = run(m, v, max_ticks=600, on_tick=lose)
    assert Phase.LAND in phases and Phase.BRAKE not in phases
    assert Command.LAND in v.commands


def test_a_reset_that_cannot_be_followed_brakes_and_lands():
    # Positions no longer line up with the plan: stop and land where it is.
    # One missed on the ground does not matter. 位置和计划对不上了：停下来原地降落。
    # 起飞前错过的重置没有关系。
    m = Mission([Takeoff(5), GoTo(45, 0, 5), Land()])
    v = FakeVehicle()
    v.s = replace(v.s, resets_missed=1)

    def lose(i, mission, vehicle):
        if mission.index == 1 and vehicle.s.x > 10:
            vehicle.s = replace(vehicle.s, resets_missed=2)
    phases = run(m, v, on_tick=lose)
    assert phases[-3:] == [Phase.BRAKE, Phase.LAND, Phase.DONE]
    assert 'could not be followed' in m.failure
    assert v.s.x < 30


def test_land_request_during_flight_brakes_first():
    m = Mission([Takeoff(5), GoTo(45, 0, 5), Land()])
    v = FakeVehicle()
    brake_points = []

    def interrupt(i, mission, vehicle):
        if mission.index == 1 and vehicle.s.x > 20 and mission.phase == Phase.RUNNING:
            mission.request_land()
        if mission.phase == Phase.BRAKE and not brake_points:
            brake_points.append(vehicle.s.x)
    phases = run(m, v, on_tick=interrupt)
    assert m.phase == Phase.DONE
    assert phases[-3:] == [Phase.BRAKE, Phase.LAND, Phase.DONE]
    assert 20 < brake_points[0] < 45                  # stopped where it was
    assert v.s.x == pytest.approx(brake_points[0], abs=1.0)


def test_brake_times_out_into_land():
    m = Mission([Takeoff(5), GoTo(45, 0, 5), Land()], MissionConfig(brake_timeout=0.5))
    v = FakeVehicle()

    def interrupt(i, mission, vehicle):
        if mission.index == 1:
            mission.request_land()
        if mission.phase == Phase.BRAKE:
            vehicle.s = replace(vehicle.s, speed=5.0)   # never slows down
    phases = run(m, v, on_tick=interrupt)
    assert phases[-3:] == [Phase.BRAKE, Phase.LAND, Phase.DONE]


def test_land_request_before_takeoff_cancels():
    m = Mission(square())
    m.request_land()
    run(m, FakeVehicle())
    assert m.phase == Phase.ABORTED


def _draining(seconds, drop_at=None, drop_to=None, vary=None):
    """
    Drain the battery in so many seconds of flight, as an on_tick for run().

    vary: a random.Random; the rate is then between half of that and all of it,
    drawn again every 8 to 25 s (a drone that climbs, hovers and flies on).
    """
    used, rate = [0.0], [1.0, 0.0]

    def tick(i, mission, vehicle):
        s = vehicle.s
        if vary is not None and s.t >= rate[1]:
            rate[:] = [vary.uniform(0.5, 1.0), s.t + vary.uniform(8.0, 25.0)]
        if s.armed:
            used[0] += rate[0] * DT / seconds
        if drop_at is not None and s.t >= drop_at:
            used[0] = max(used[0], 1.0 - drop_to)
        vehicle.s = replace(s, battery=1.0 - used[0])
    return tick


def _as_the_link(drain, lost_from=math.inf, lost_to=math.inf, every=1.0, stale=5.0,
                 gap_from=math.inf, gap_for=0.0, noise=None):
    """
    Give the mission the charge as px4_link does, as an on_tick for run().

    drain: an on_tick that sets the true charge (_draining). The charge is sampled
    every so often, not on every step; each sample is given with the time it was
    taken and for stale seconds after it, then NaN (px4_link, BATTERY_STALE_S). No
    sample is taken from lost_from to lost_to. The first form of these tests gave a
    fresh charge on every step and NaN the moment it was lost, which the link never
    does (Codex, PR 71). noise: added to each sample (a function of nothing).

    From gap_from, for gap_for seconds, no vehicle state reaches the mission (it
    holds, and takes the wait off its clock) while the drone hovers and its battery
    drains on, as on a real drone whose telemetry stops for a while (Codex, PR 72).

    tick.true is the true charge while last armed. tick.over is the most the charge
    the budget was kept on (Mission.charge) lay above the true one, on each of
    tick.checked steps, tick.blind of them with no reading: every step, until the
    drone turns for home, from when the mission has been given samples MEASURED_S
    apart in flight. That is this test's
    own account of what it gave (seen), not the mission's of what it kept: asked of
    the mission's own state, a mission that lost the rate it had learnt was no
    longer checked for it: the charge was kept 9% too high in one case while 3000
    random flights passed (the reviewer, PR 72).

    tick.samples: each sample the mission was given flying, (when, % of a full charge),
    for a telling of a sudden drop that is not the mission's (test_battery.expected);
    tick.when: on which step, later than when it was taken after a gap in the state.
    """
    sample = [-math.inf, math.nan]
    handed = [-math.inf]
    given, held, seen, flying = [None], [], [], []

    def tick(i, mission, vehicle):
        if (given[0] is not None and mission.failure is None
                and mission.phase in (Phase.RUNNING, Phase.HOLD)
                and seen and seen[-1] - seen[0] >= MEASURED_S):
            tick.checked += 1
            tick.blind += vehicle.s.t - sample[0] > stale
            tick.over = max(tick.over, mission.charge(vehicle.s) - given[0])
        if gap_from <= vehicle.s.t < gap_from + gap_for - 1e-9:
            if not held:
                held.append(vehicle.s)
            vehicle.s = replace(held[0], t=vehicle.s.t)     # hovering where it was
        elif held and not vehicle.s.connected:
            vehicle.s = replace(held[0], t=vehicle.s.t)
        drain(i, mission, vehicle)
        s = vehicle.s
        if s.armed:
            tick.true = s.battery
        if s.armed and s.offboard and not flying:
            flying.append(s.t)
        if not lost_from < s.t <= lost_to and s.t - sample[0] >= every - 1e-9:
            sample[:] = [s.t, s.battery + (noise() if noise else 0.0)]
        given[0] = s.battery
        vehicle.s = replace(s, battery_t=sample[0],
                            battery=sample[1] if s.t - sample[0] < stale else math.nan)
        if gap_from <= s.t < gap_from + gap_for - 1e-9:
            vehicle.s = VehicleState(t=s.t, connected=False, position_valid=False)
        elif (flying and sample[0] >= flying[0] and not math.isnan(vehicle.s.battery)
              and sample[0] not in seen[-1:]):
            seen.append(sample[0])
        if vehicle.s.connected and not math.isnan(vehicle.s.battery) and sample[0] > handed[0]:
            handed[0] = sample[0]
            if mission.phase in FLYING_PHASES and vehicle.s.armed:
                tick.samples.append((sample[0], 100.0 * sample[1]))
                tick.when.append(vehicle.s.t)
    tick.true, tick.over, tick.checked, tick.blind = 1.0, -math.inf, 0, 0
    tick.samples, tick.when = [], []
    return tick


# What the mission needs between two samples to have measured a rate
# (MissionConfig.battery_measure), and one sample more: the mission takes its first
# a step after this test sees the drone flying.
MEASURED_S = MissionConfig().battery_measure + 1.0


def test_the_battery_budget_sends_the_drone_home_the_way_it_came():
    """
    Each leg must leave the way home, a wait, the landing and the reserve in the battery.

    A square of 30 m legs takes 45 s. On a battery of 900 s it is flown whole; on one
    of 170 s the drone turns back, the way it came, and lands at home with over 15%.
    (The hover is work still to do: without it the rest of the plan would itself be
    the way home, and from the far corner no longer than the way back.)
    """
    plan = [Takeoff(5), GoTo(30, 0, 5), GoTo(30, 30, 5), GoTo(0, 30, 5), Hover(1), ReturnHome()]
    m, v = Mission(plan), FakeVehicle()
    run(m, v, on_tick=_draining(900.0))
    assert m.phase == Phase.DONE and m.failure is None and m.battery > 0.85
    m, v, events = Mission(plan), FakeVehicle(), []
    run(m, v, on_tick=_draining(170.0), events=events)
    assert m.phase == Phase.DONE and m.failure.startswith('battery at ')
    assert any('back the way it came' in e for _, e in events)
    assert (0, 30, 5) not in m.flown and (30, 30, 5) in m.flown     # turned back at the far corner
    assert math.hypot(v.s.x, v.s.y) < 0.6 and v.s.landed
    assert m.battery >= 0.15


def test_no_takeoff_without_a_battery_reading():
    """A charge that is not known budgets nothing: the drone is not armed."""
    plan = [Takeoff(5), GoTo(30, 0, 5), ReturnHome()]
    m, v = Mission(plan), FakeVehicle()
    v.s = replace(v.s, battery=math.nan)
    run(m, v)
    assert m.phase == Phase.ABORTED and m.failure.startswith('no battery reading from PX4')
    assert Command.ARM not in v.commands and v.s.landed
    # Nor on one that stopped before the drone was ready: a sample is the reading for 5 s.
    m, v = Mission(plan), FakeVehicle()

    def late(i, mission, vehicle):
        vehicle.s = replace(vehicle.s, landed=vehicle.s.t > 8.0,
                            battery=1.0 if vehicle.s.t < 1.0 else math.nan)
    run(m, v, on_tick=late)
    assert m.phase == Phase.ABORTED and m.failure.startswith('no battery reading from PX4')
    assert Command.ARM not in v.commands


def test_a_battery_no_longer_heard_in_flight_sends_the_drone_home():
    """
    No reading, with a rate measured in this flight: home 30 s after the last sample.

    PX4 SITL's battery simulator stopped once (log/eval_m2/20261220-154220): the reading
    stayed at 100% and the drone flew a whole job on a battery that held a third of it.
    A battery of 3000 s, so that the charge reckoned meanwhile turns nothing.
    """
    plan = [Takeoff(5), GoTo(30, 0, 5), Hover(60), Hover(60), GoTo(30, 30, 5), ReturnHome()]
    tick = _as_the_link(_draining(3000.0), 40.0, math.inf)
    m, v, events = Mission(plan), FakeVehicle(), []
    run(m, v, on_tick=tick, events=events)
    assert m.phase == Phase.DONE and m.failure.startswith('no battery reading for 30 s')
    turned = [t for t, e in events if 'no battery reading' in e]
    assert 70.0 < turned[0] <= 71.0, turned          # the last sample at 40 s
    assert math.hypot(v.s.x, v.s.y) < 0.6 and v.s.landed
    assert 0.98 < m.battery < 0.99                 # the last charge received, not NaN


@pytest.mark.parametrize('back', [math.inf, 14.0, 19.0])
def test_a_reading_lost_before_a_rate_is_measured_sends_the_drone_home_at_once(back):
    """
    No reading and no rate of this flight's own to reckon with: home, 5 s after the sample.

    A battery of 140 s spends over six times battery_rate: reckoned on at that guess for
    the 30 s of the other rule, the charge is kept 18% too high. (It was one of 90 s until
    a drain that steep became a sudden drop: test_battery.py.) The reading back,
    before the drone turns or after: one that is back within the 5 s changes nothing,
    and a drone that has turned for home flies home.
    """
    plan = [Takeoff(5), GoTo(30, 0, 5), Hover(60), GoTo(30, 30, 5), ReturnHome()]
    tick = _as_the_link(_draining(140.0), 12.0, back)
    m, v, events = Mission(plan), FakeVehicle(), []
    run(m, v, on_tick=tick, events=events)
    turned = [t for t, e in events if 'no battery reading for 5 s and no rate measured' in e]
    if back == 14.0:
        assert not turned and m.failure.startswith('battery at ')
    else:
        assert m.failure.startswith('no battery reading for 5 s and no rate measured')
        assert 16.0 < turned[0] <= 16.2, turned      # the last sample at 11 s
        assert (30, 30, 5) not in m.flown
    assert m.phase == Phase.DONE and math.hypot(v.s.x, v.s.y) < 0.6 and v.s.landed
    assert tick.true >= 0.15
    assert m.emergency is None and expected(tick.samples, v.s.t) is None


def test_a_drone_returning_as_planned_is_not_turned_back_for_the_battery():
    """
    On the plan's own ReturnHome, neither a lost reading nor a short charge turns it.

    Codex, PR 68: 10 m from home, 30 s without a reading sent it back along the trail.
    """
    square = [Takeoff(5), GoTo(35, 0, 5), GoTo(35, 35, 5), GoTo(0, 35, 5)]
    # The way home as one ReturnHome, and as HouseTask plans it: legs, then ReturnHome.
    for plan, lost in [(square + [ReturnHome()], True), (square + [ReturnHome()], False),
                       (square + [GoTo(0, 0, 5), ReturnHome()], True),
                       (square + [GoTo(0, 0, 5), ReturnHome()], False),
                       (square + [GoTo(0, 15, 5), GoTo(0, 0, 5), Land()], True),
                       (square + [GoTo(0, 15, 5), ReturnHome()], False)]:
        drain, since, short = _draining(3000.0), [], []

        def tick(i, mission, vehicle):
            # From 52% down by 0.8% a second on the way home, to 5% at the least: short of
            # what the budget asks, and no sudden drop (it was 5% at once before).
            drain(i, mission, vehicle)
            s = vehicle.s
            if mission.index >= 4:
                since.append(s.t)
                charge = max(0.05, s.battery - 0.48 - 0.008 * (s.t - since[0]))
                vehicle.s = replace(s, battery=math.nan if lost else charge)
                if mission.phase == Phase.RUNNING and not lost:
                    short.append(mission.battery_needed(vehicle.s)[0] > charge)
            else:
                vehicle.s = replace(s, battery=s.battery - 0.48)
        m, v = Mission(plan, MissionConfig(max_speed=1.0)), FakeVehicle()
        run(m, v, on_tick=tick)
        assert since[-1] - since[0] > 31.0             # long enough for the reading to be missed
        assert lost or any(short)                      # the budget would have turned it
        assert m.failure is None and m.phase == Phase.DONE and m.emergency is None
        assert list(m.plan) == plan                    # no way back added
        assert math.hypot(v.s.x, v.s.y) < 0.6 and v.s.landed


def test_work_before_a_planned_return_is_left_for_the_battery_and_the_plan_flown_home():
    """
    Hovering with only the way home left: leave the hover, fly the plan's way home.

    Codex, PR 68: the reading lost as a 60 s hover began, the hover was flown whole.
    """
    plan = [Takeoff(5), GoTo(30, 0, 5), GoTo(30, 30, 5), GoTo(0, 30, 5), Hover(60), ReturnHome()]
    for lost in (True, False):
        drain, hover = _draining(3000.0), []

        def tick(i, mission, vehicle):
            # From 41.5%, 9% less as the hover begins: due at once, and no sudden drop (it was
            # 5% at once before).
            drain(i, mission, vehicle)
            charge = vehicle.s.battery - 0.585 - (0.09 if mission.index >= 4 else 0.0)
            vehicle.s = replace(vehicle.s, battery=math.nan if lost and mission.index >= 4
                                else charge)
            if mission.index == 4:
                hover.append(vehicle.s.t)
        m, v, events = Mission(plan), FakeVehicle(), []
        run(m, v, on_tick=tick, events=events)
        assert m.failure.startswith('no battery reading' if lost else 'battery at 3')
        assert hover[-1] - hover[0] < (31.0 if lost else 1.0)
        assert any("for the plan's own way home" in e for _, e in events)
        assert list(m.plan) == plan and m.phase == Phase.DONE
        assert math.hypot(v.s.x, v.s.y) < 0.6 and v.s.landed


def test_a_leg_that_closes_a_loop_is_flown_out_when_that_is_the_shorter_way_home():
    """
    Short of charge 5 m before a point passed earlier: on to it, not back round the loop.

    Codex, PR 68: the budget counted the way from the leg's end, the abort flew the
    loop backwards, 193 s against 84 s.
    """
    plan = [Takeoff(5), GoTo(10, 0, 5), GoTo(10, 30, 5), GoTo(40, 30, 5), GoTo(40, 0, 5),
            GoTo(10, 0, 5), Hover(30), GoTo(10, -20, 5), ReturnHome()]
    drain, since = _draining(3000.0), []

    def tick(i, mission, vehicle):
        drain(i, mission, vehicle)
        if mission.index == 5 and vehicle.s.x < 15.0 and not mission.failure:
            vehicle.s = replace(vehicle.s, battery=0.20)
            since.append(len(vehicle.setpoints))
    m, v, events = Mission(plan, MissionConfig(max_speed=1.0)), FakeVehicle(), []
    run(m, v, on_tick=tick, events=events)
    assert m.failure.startswith('battery at 20%')
    assert any('on to the end of this leg' in e for _, e in events)
    back = [(g.north, g.east) for g in m.plan[6:] if isinstance(g, GoTo)]
    assert back == [(0, 0)] and isinstance(m.plan[-1], Land)
    assert math.hypot(v.s.x, v.s.y) < 0.6 and v.s.landed
    assert max(sp.y for sp in v.setpoints[since[0]:]) < 1.0    # not round the loop again


def test_a_hold_on_the_way_home_is_cut_short_when_the_charge_will_not_cover_the_way_back():
    """
    A leg home times out 5 m from home: the way back is the whole trail, and is budgeted.

    Codex, PR 68: the plan's short way home was still counted through the hold, the
    wait was sat out, and the drone landed with 12.7%.
    """
    plan = [Takeoff(5), GoTo(30, 0, 5), GoTo(30, 30, 5), GoTo(0, 30, 5), GoTo(0, 0, 5),
            ReturnHome()]
    drain = _draining(350.0)

    def tick(i, mission, vehicle):
        drain(i, mission, vehicle)
        if mission.index == 4 and mission.phase in (Phase.RUNNING, Phase.HOLD) \
                and not mission.failure and vehicle.s.y < 5.0:
            vehicle.s = replace(vehicle.s, y=5.0)
    m, v, events = Mission(plan, MissionConfig(max_speed=1.0, leg_timeout=5.0)), FakeVehicle(), []
    phases = run(m, v, on_tick=tick, events=events)
    assert Phase.HOLD in phases and m.phase == Phase.DONE
    assert any('battery at' in e and 'back the way it came' in e for _, e in events)
    assert not any('nobody took over' in e for _, e in events)     # the wait was not sat out
    assert m.battery >= 0.15
    assert math.hypot(v.s.x, v.s.y) < 0.6 and v.s.landed


def test_a_leg_flown_out_for_the_battery_that_cannot_be_flown_goes_back_the_way_it_came():
    """The leg closing the loop is blocked 5 m from its end: back round it, not down there."""
    plan = [Takeoff(5), GoTo(10, 0, 5), GoTo(10, 30, 5), GoTo(40, 30, 5), GoTo(40, 0, 5),
            GoTo(10, 0, 5), Hover(30), GoTo(10, -20, 5), ReturnHome()]
    drain = _draining(3000.0)

    def tick(i, mission, vehicle):
        drain(i, mission, vehicle)
        if mission.index == 5 and vehicle.s.x < 25.0 and not mission.failure:
            vehicle.s = replace(vehicle.s, battery=0.30)
        if mission.index == 5 and vehicle.s.x < 15.0 and mission.phase == Phase.RUNNING \
                and not any('flown out' in e for _, e in events):
            vehicle.s = replace(vehicle.s, x=15.0)
    m, v, events = Mission(plan, MissionConfig(max_speed=1.0, leg_timeout=5.0)), FakeVehicle(), []
    run(m, v, on_tick=tick, events=events)
    assert any('on to the end of this leg' in e for _, e in events)
    assert any('on the leg flown out for the battery: back the way it came' in e
               for _, e in events)
    assert not any('landing where it is' in e for _, e in events)
    assert m.phase == Phase.DONE and math.hypot(v.s.x, v.s.y) < 0.6 and v.s.landed


def test_passing_over_the_takeoff_point_with_work_left_is_not_the_way_home():
    """
    Short of charge hovering over the takeoff point, with a leg out still planned: land.

    Codex, PR 68: the point counted as the plan's way home, the plan was flown on with
    the battery no longer asked, and the drone landed with 11.9%.
    """
    plan = [Takeoff(5), GoTo(10, 0, 5), GoTo(0, 0, 5), Hover(10), GoTo(30, 0, 5), Hover(20),
            ReturnHome()]
    m, v, events = Mission(plan, MissionConfig(max_speed=1.0)), FakeVehicle(), []
    run(m, v, on_tick=_draining(130.0), events=events)
    assert m.phase == Phase.DONE and m.failure.startswith('battery at ')
    assert (30, 0, 5) not in m.flown and m.battery >= 0.15
    assert math.hypot(v.s.x, v.s.y) < 0.6 and v.s.landed


def test_a_last_leg_away_from_home_is_not_taken_for_the_way_home():
    """
    The plan ends with a leg outwards and ReturnHome: short on that leg, turn back now.

    Codex, PR 68: the ways home were compared from the leg's end, where the plan's
    return is the shorter, so the leg counted as going home, the battery was not
    asked, and the drone landed with 12.9%. From where it is, back is shorter.
    """
    plan = [Takeoff(5), GoTo(15, 0, 5), GoTo(15, 15, 5), Hover(1), GoTo(45, 15, 5), ReturnHome()]
    m, v, events = Mission(plan, MissionConfig(max_speed=0.5)), FakeVehicle(), []
    run(m, v, on_tick=_draining(260.0), events=events)
    assert m.phase == Phase.DONE and (m.failure or '').startswith('battery at ')
    assert any('back the way it came' in e for _, e in events)
    assert (45, 15, 5) not in m.flown and m.battery >= 0.15
    assert math.hypot(v.s.x, v.s.y) < 0.6 and v.s.landed


def _random_plan(rng):
    """Return a plan of a few legs on a 10 m grid: loops, passes over home, hovers."""
    grid = [-30, -20, -10, 0, 10, 20, 30]
    pts, plan = [(0, 0)], [Takeoff(5)]
    for _ in range(rng.randint(2, 7)):
        kind = rng.random()
        if kind < 0.15 and len(pts) > 2:
            p = rng.choice(pts[:-1])            # back to a point passed: a loop, or home
        elif kind < 0.25:
            p = (0, 0)
        else:
            p = (rng.choice(grid), rng.choice(grid))
        if p == pts[-1]:
            continue
        pts.append(p)
        plan.append(GoTo(p[0], p[1], rng.choice([5, 5, 8])))
        if rng.random() < 0.35:
            plan.append(Hover(rng.choice([2, 10, 30])))
    if rng.random() < 0.3 and pts[-1] != (0, 0):
        plan += [GoTo(0, 0, 5), rng.choice([ReturnHome(), Land()])]
    else:
        plan.append(ReturnHome())
    return plan


# Seeds that landed short or away from home on earlier versions of the budget
# (PR 68: 41c76b5 and 74942ca), found by running 3000 of them.
_ONCE_WRONG = [504, 578, 646, 683, 696, 974, 1046, 1386, 1867, 1964, 2878]
# In these a leg times out on the way back. Fewer do since the flight first waits for its
# drain to be measured: with these there are as many as before.
_TIMED_OUT_COMING_BACK = [300, 363, 424, 505, 602, 666, 671, 678, 693, 694]


def _fly_random(seed, leg=None, vary=False, noise=0.0):
    """
    Fly a seed's random plan on its battery, or on the shortest above it with no sudden drop.

    Some of the drains drawn are sudden drops, steep or across a gap in the readings
    (section 4.4 of docs/designs/sudden-battery-drop.md, told by test_battery.expected):
    the mission must tell each of them on the same tick, take it from the plan and, with
    no keeper here, bring the drone down at the takeoff point by what it flew. Those
    batteries are then made to last a tenth longer, and again, until there is no drop.
    Every seed is so flown on an ordinary drain too, and held to the budget.
    """
    for k in range(20):
        flight = _fly_random_on(seed, 1.1 ** k, leg, vary, noise)
        if flight is None:
            return None
        m, v, events, charge, lost, link = flight
        told = expected(link.samples, v.s.t)
        if told is None:
            assert m.emergency is None, (seed, k, m.drop.why)
            return flight
        told = max([told] + [when for (t, _), when in zip(link.samples, link.when) if t <= told])
        assert m.drop.confirmed == pytest.approx(told, abs=DT + 1e-6), (seed, k)
        _fly_random.drops += 1
        if m.emergency is not None:
            assert v.s.landed and m.failure.startswith('a sudden battery drop'), (seed, k)
            assert math.hypot(v.s.x, v.s.y) < 0.6, (seed, k)
    raise AssertionError(f'seed {seed}: every battery tried drops')


_fly_random.drops = 0         # how many flights were sudden drops, for the counts


def _fly_random_on(seed, longer, leg=None, vary=False, noise=0.0):
    """
    Fly the random plan of a seed against the fake vehicle and say how it ended.

    The charge comes as the link gives it (_as_the_link): a sample a second, the
    last one for 5 s after they stop. A steady drain of 90 to 700 s for a full
    charge, 1 to 3 m/s, a leg timed out in some (leg overrides which; 0 for none),
    the reading lost in some, for good or for a while, from as early as arming,
    and in some no vehicle state for 2 to 12 s. Returns None for a plan the check
    rejects, else the mission, the vehicle, its events, the true charge
    at the end (the reading may be lost), whether the reading was lost, and the
    link the charge came by, with what it checked (_as_the_link).

    longer: the drain drawn lasts so many times as long. vary: the drain changes through
    the flight (_draining). noise: each sample is off by up to so much of a full charge,
    either way.
    """
    import random
    rng, other = random.Random(seed), random.Random(seed + 1000003)
    plan = _random_plan(rng)
    drain = _draining(longer * rng.choice([90, 120, 160, 220, 300, 450, 700]),
                      vary=other if vary else None)
    noisy = (lambda: other.uniform(-noise, noise)) if noise else None
    speed = rng.choice([1.0, 2.0, 3.0])
    timed_out = rng.choice([0, 0, 0, 1, 2, 3, 4])
    lost_at = rng.choice([None, None, None, 15.0, 30.0, 40.0, 60.0, 80.0])
    lost_for = rng.choice([math.inf, math.inf, 8.0, 20.0, 45.0])      # then heard again
    if lost_at is not None and rng.random() < 0.15:
        lost_at = rng.choice([0.5, 1.5, 3.0, 7.0, 10.0])    # while arming, or soon after
    gap_at = rng.choice([math.inf, math.inf, 12.0, 30.0, 60.0])   # no vehicle state
    gap_for = rng.choice([2.0, 6.0, 12.0])
    if lost_at is None:
        tick = _as_the_link(drain, gap_from=gap_at, gap_for=gap_for, noise=noisy)
    else:
        tick = _as_the_link(drain, lost_at, lost_at + lost_for, gap_from=gap_at,
                            gap_for=gap_for, noise=noisy)
    try:
        m = Mission(plan, MissionConfig(max_speed=speed,
                                        time_out_at_leg=timed_out if leg is None else leg))
    except PlanRejected:
        return None
    v, events = FakeVehicle(), []
    run(m, v, on_tick=tick, events=events)
    return m, v, events, tick.true, lost_at is not None, tick


@pytest.mark.parametrize(('seeds', 'turned', 'again', 'reckoned', 'no_rate', 'checked'),
                         [([*range(300), *_TIMED_OUT_COMING_BACK], 130, 15, 2, 40, (120, 30)),
                          ([*_ONCE_WRONG, 746, 774, 859], 11, 4, 0, 0, (2, 0))])
def test_random_plans_come_home_with_the_reserve(seeds, turned, again, reckoned, no_rate,
                                                 checked):
    """
    Whatever the plan and the battery: down at the takeoff point, with 15% or more.

    The ways home were got wrong case by case in review (PR 68) until they were
    checked like this: of 3000 such flights 3 and then 11 landed short on two
    earlier versions. No flight is set aside, and the counts say what was checked
    (the first form of this test skipped 4 of the 11 without saying so):

    - Every flight ends on the ground with 15% or more, by the true charge: one
      that lost its reading too, budgeted on the charge reckoned from the last one
      heard (Mission.charge). Before that, 14 of 1526 such flights among 3000 came
      down with less, the lowest with 4%.
    - On every step the charge the budget is kept on is no more than the true one
      (by 0.2%), the reading lost or not, through a wait for PX4 too: from when the
      flight was given samples 20 s apart, by this test's own account of what it gave
      (_as_the_link), until the drone turns for home. 'checked' counts the flights
      with such steps and 'blind' those with such steps and no reading: a check that
      no longer ran would show there.
    - A flight that loses its reading before it has such samples goes home for
      that ('no rate'), not on a guessed rate.
    - Every flight ends at the takeoff point, but one whose leg was timed out on
      the way back: there the drone lands where it is (_time_out), another rule.
      Each of those is flown again with no leg timed out and held to all of it.
    """
    counts = {'turned': 0, 'again': 0, 'home': 0, 'lost': 0, 'reckoned': 0, 'no rate': 0,
              'checked': 0, 'blind': 0}
    for seed in seeds:
        flight = _fly_random(seed)
        assert flight is not None, seed          # the plans made here all pass the check
        m, v, events, charge, lost, link = flight
        assert m.phase == Phase.DONE and v.s.landed, seed
        assert charge >= 0.15, (seed, charge)
        if any('on the way back: landing where it is' in e for _, e in events):
            counts['again'] += 1
            assert link.over <= 0.002, (seed, link.over)
            m, v, events, charge, lost, link = _fly_random(seed, leg=0)
            assert m.phase == Phase.DONE and v.s.landed, seed
        assert math.hypot(v.s.x, v.s.y) < 0.6, (seed, v.s.x, v.s.y)
        assert charge >= 0.15, (seed, charge)
        assert link.over <= 0.002, (seed, link.over)     # never kept on more than there is
        assert not math.isnan(m.battery), seed           # none took off without a reading
        counts['checked'] += link.checked > 0
        counts['blind'] += link.blind > 0
        counts['no rate'] += 'no rate measured' in (m.failure or '')
        counts['home'] += 1
        counts['lost'] += lost
        counts['reckoned'] += 'reckoned' in (m.failure or '')
        counts['turned'] += bool(
            m.failure and m.failure.startswith(('battery at', 'no battery')))
    print(f'{len(seeds)} flights: {counts}, sudden drops told {_fly_random.drops}')
    assert counts['home'] == len(seeds)
    assert counts['turned'] >= turned and counts['again'] >= again, counts
    assert counts['reckoned'] >= reckoned and counts['no rate'] >= no_rate, counts
    assert counts['checked'] >= checked[0] and counts['blind'] >= checked[1], counts


def _short_legs(rng):
    """Return a plan of 3 to 30 short legs, most of them turning about, some high up."""
    p, plan, alt = (0.0, 0.0), [Takeoff(5)], 5.0
    way, about = rng.uniform(-math.pi, math.pi), rng.random() < 0.6
    for _ in range(rng.randint(3, 30)):
        way += (math.pi + rng.uniform(-0.5, 0.5)) if about else rng.uniform(-math.pi, math.pi)
        d = rng.choice([0.6, 1.0, 1.0, 2.0, 3.0, 8.0])
        q = (p[0] + d * math.cos(way), p[1] + d * math.sin(way))
        if max(abs(q[0]), abs(q[1])) > 35.0:
            continue
        if rng.random() < 0.12:
            alt = rng.choice([3.0, 5.0, 8.0, 15.0, 25.0])
        look = rng.choice([(2 * q[0] - p[0], 2 * q[1] - p[1])] * 4 + [None, (0.0, 0.0)])
        plan.append(GoTo(*q, alt, look_at=look))
        p = q
    return plan + [ReturnHome()]


def _at_the_edge(seed):
    """
    Fly a plan of short legs on the least battery with which it waits the whole hold out.

    Its last leg of 2 m or more times out. A battery a little smaller has the hold cut
    short; with this one the way home begins with nothing to spare but what the budget
    keeps: what it leaves out of the way home shows in the charge at the end. Returns
    (the true charge at the end, the battery in s), None where the plan has no such leg.
    """
    import random
    plan = _short_legs(random.Random(seed))
    at, legs = (0.0, 0.0, 5.0), 0
    for g in plan[1:-1]:
        legs += math.dist(at, (g.north, g.east, g.altitude)) >= 2.0
        at = (g.north, g.east, g.altitude)
    if not legs:
        return None
    low, high, left = 110.0, 700.0, None
    for _ in range(8):
        pack = (low + high) / 2
        m, v, events = Mission(plan, MissionConfig(time_out_at_leg=legs)), SlowVehicle(), []
        link = _as_the_link(_draining(pack))
        run(m, v, on_tick=link, events=events, max_ticks=40000)
        # Too small to say: a drain as fast as a sudden drop; or home already for the
        # battery when that leg comes, which then times out on the way back (_time_out).
        if m.emergency is not None or any('landing where it is' in e for _, e in events):
            low = pack
            continue
        assert v.s.landed and math.hypot(v.s.x, v.s.y) < 0.8, (seed, pack)
        assert link.true >= 0.15, (seed, pack, link.true)
        if any('nobody took over' in e for _, e in events):
            high, left = pack, (link.true, pack)
        else:
            low = pack
    return left


# These had 13.3 to 14.9% left with the turns limited to 45 degrees/s and not in the budget,
# of 55 plans among 150 seeds; the least was 21.7% with them in it.
_SHORT_OF_TURNS = [7, 44, 61, 80, 81, 87, 99]


@pytest.mark.parametrize('seeds,least', [(_SHORT_OF_TURNS, 7), (range(100, 110), 2)])
def test_the_budget_covers_the_turns_of_the_way_home(seeds, least):
    """
    Short legs that turn about, a hold waited out, a battery just enough: 15% at the end.

    A leg is flown when its end is reached and its heading (_arrived): one of 1 m that
    turns about takes 4 s to turn. Budgeted by its length alone, a way home of 13 such legs
    took 61.7 s for 47 (the owner's reviewer, 2026-12-24).
    """
    left = [x for x in map(_at_the_edge, seeds) if x is not None]
    print(f'{len(left)} plans, at the end {[round(100 * c, 1) for c, _ in left]}%')
    assert len(left) >= least


def _there_and_half_back(step=0.6, legs=30, up=5):
    """
    Return a plan of legs three steps out and one back, faced one way: no turn on them.

    On the way home every one of them turns about: 1 s a leg out, and 6 s a leg back.
    """
    return ([Takeoff(up)] + [GoTo((i + 2 * (i % 2)) * step, 0, up) for i in range(1, legs + 1)]
            + [Hover(5), ReturnHome()])


@pytest.mark.parametrize(('pack', 'up'), [(105, 5), (125, 5), (150, 5), (160, 5), (200, 5),
                                          (100, 20)])
def test_a_short_battery_is_not_found_out_too_far_from_home(pack, up):
    """
    A steady drain, nothing timed out, no fault: 15% at the end, though the battery is short.

    The way home costs six times what the way out does here. Budgeted on a guess until the
    drain was measured, 20 s and 25 legs out, the drone came down with 13.7% on 160 s and
    7.9% on 150 s, where the version that turned at once had 61% and 59% (the owner's
    reviewer, 2026-12-24).
    """
    m, v = Mission(_there_and_half_back(up=up)), SlowVehicle()
    link = _as_the_link(_draining(pack))
    run(m, v, on_tick=link, max_ticks=40000)
    assert m.phase == Phase.DONE and m.emergency is None
    assert m.failure.startswith('battery at') and math.hypot(v.s.x, v.s.y) < 0.6
    assert link.true >= 0.15, link.true


def test_steady_drains_and_short_legs_come_home_with_the_reserve():
    """The same for random plans of short legs, on batteries from the shortest there are."""
    import random
    least, turned = 1.0, 0
    for seed in range(60):
        rng = random.Random(seed)
        plan = (_short_legs(rng) if seed % 3 else
                _there_and_half_back(rng.uniform(0.3, 1.0), rng.randint(15, 36)))
        m, v = Mission(plan), SlowVehicle()
        link = _as_the_link(_draining(rng.uniform(100.0, 260.0)))
        run(m, v, on_tick=link, max_ticks=40000)
        assert m.phase == Phase.DONE and m.emergency is None, seed
        assert math.hypot(v.s.x, v.s.y) < 0.8 and link.true >= 0.15, (seed, link.true)
        least, turned = min(least, link.true), turned + (m.failure is not None)
    print(f'least {100 * least:.1f}%, {turned} turned for the battery')
    assert turned >= 25


def test_nothing_leads_away_from_the_takeoff_point_before_the_drain_is_measured():
    """
    Until samples of the flight lie 20 s apart, by this test's account, it stays; then it goes.

    Work at the takeoff point is done meanwhile. A charge told in whole percent, that has not
    fallen yet, ends the wait as well; a reading that stops ends it with the landing.
    """
    here = [GoTo(0, 0, 5, look_at=(0, 9)), Scan('a'), GoTo(0, 0, 5, look_at=(-9, 0))]
    for name, plan in (('bare', [Takeoff(5), GoTo(20, 0, 5), ReturnHome()]),
                       ('up', [Takeoff(5), GoTo(0, 0, 15), ReturnHome()]),
                       ('by steps', [Takeoff(5), *(GoTo(0.4 * k, 0, 5) for k in range(1, 30)),
                                     ReturnHome()]),
                       ('work', [Takeoff(5), *here, GoTo(20, 0, 5), ReturnHome()]),
                       ('long', [Takeoff(5), *here, Hover(40), GoTo(20, 0, 5), ReturnHome()])):
        for charge in ('steady', 'whole', 'lost'):
            link = _as_the_link(_draining(3000.0 if charge == 'whole' else 900.0),
                                lost_from=12.0 if charge == 'lost' else math.inf)
            gone, first = [], []

            def tick(i, mission, vehicle):
                link(i, mission, vehicle)
                s = vehicle.s
                if charge == 'whole':
                    vehicle.s = s = replace(s, battery=round(s.battery + 0.004, 2))
                if mission.phase == Phase.RUNNING and mission.scan_pending('a'):
                    mission.scan_done(True)
                if mission.phase == Phase.RUNNING and not first:
                    first.append(s.t)
                if mission.flown and not gone and (
                        math.hypot(s.x, s.y) > 0.6 or abs(s.z + 5.0) > 0.6) \
                        and mission.phase == Phase.RUNNING:
                    gone.append(s.t)
            m, v, events = Mission(plan), SlowVehicle(), []
            run(m, v, on_tick=tick, events=events)
            idle = [t for t, e in events if 'until the drain of the battery is measured' in e]
            assert m.phase == Phase.DONE and v.s.landed, (name, charge)
            if charge == 'lost':
                assert not gone and 'no rate measured' in m.failure, (name, m.failure)
                continue
            assert m.failure is None and len(idle) == (name != 'long'), (name, charge, idle)
            took = gone[0] - first[0]
            assert MEASURED_S <= took, (name, charge, took)
            if name not in ('long', 'by steps'):
                assert took <= MEASURED_S + 3.0, (name, charge, took)


@pytest.mark.parametrize('kind', ['lost', 'short'])
@pytest.mark.parametrize('legs', [[GoTo(8, 0, 2)], [GoTo(0, 0, 2), GoTo(9, 0, 2)]])
def test_no_way_home_leads_away_before_the_drain_is_measured(kind, legs):
    """
    No reading, or too little charge, during the wait: down where it is, whatever the plan.

    From 10 m up a plan that goes down and out and home is sooner on the ground than PX4's
    landing at 0.4 m/s: taken for the way home, it flew the drone 8 m off with no reading
    (the owner's reviewer, 2026-12-24).
    """
    m, v, far = Mission([Takeoff(10), *legs, ReturnHome()]), SlowVehicle(), []
    link = _as_the_link(_draining(900.0), lost_from=9.0 if kind == 'lost' else math.inf)

    def tick(i, mission, vehicle):
        link(i, mission, vehicle)
        if kind == 'short':
            vehicle.s = replace(vehicle.s, battery=vehicle.s.battery - 0.75)
        far.append(math.hypot(vehicle.s.x, vehicle.s.y))
    run(m, v, on_tick=tick)
    assert m.phase == Phase.DONE and max(far) < 0.5
    assert m.failure.startswith('no battery reading' if kind == 'lost' else 'battery at')


def test_random_plans_come_home_on_a_drain_that_varies_and_a_reading_that_is_off():
    """
    The same with what a real battery does: a rate that changes, samples off by 0.5%.

    The rate a lost reading is reckoned on with is the highest measured in the
    flight and is never lowered, so a spell of high drain or a sample that is off
    could send a drone home early. Of 2000 flights it cost few: 464 flew their
    plan out on a steady drain, 458 with samples off by up to 0.5% and 456 by up
    to 1%; none came down under 15%, steady or varying.
    """
    home = 0
    for seed in range(150):
        m, v, events, charge, lost, link = _fly_random(seed, vary=True, noise=0.005)
        assert m.phase == Phase.DONE and v.s.landed, seed
        assert charge >= 0.15, (seed, charge)
        if any('on the way back: landing where it is' in e for _, e in events):
            m, v, events, charge, lost, link = _fly_random(seed, leg=0, vary=True, noise=0.005)
        assert math.hypot(v.s.x, v.s.y) < 0.6 and charge >= 0.15, (seed, charge)
        home += m.failure is None
    assert home >= 30, home          # and not by sending every flight home


def test_a_reading_that_stops_leaves_the_budget_kept_on_the_charge_reckoned():
    """
    Without a reading the charge is reckoned from the last one, and the budget kept.

    A battery of 200 s, the reading lost 45 s into a flight out along 45 m at
    2 m/s and a hover there. The budget's line is crossed some seconds on, within
    battery_silent: the drone turns then, by the charge reckoned, not 30 s after
    the last reading, and comes down with the reserve. With the reading back before the line, the
    turn is by the reading.
    """
    plan = [Takeoff(5), GoTo(45, 0, 5), Hover(60), ReturnHome()]

    def flight(lost_from, lost_to):
        tick = _as_the_link(_draining(200.0), lost_from, lost_to)
        m, v, events = Mission(plan, MissionConfig(max_speed=2.0)), FakeVehicle(), []
        run(m, v, on_tick=tick, events=events)
        assert m.phase == Phase.DONE and v.s.landed and math.hypot(v.s.x, v.s.y) < 0.6
        return m, tick.true
    whole, left = flight(math.inf, math.inf)
    assert whole.failure.startswith('battery at ') and 'reckoned' not in whole.failure
    blind, left_blind = flight(45.0, math.inf)
    assert blind.failure.startswith('battery at about ') and 'reckoned' in blind.failure
    assert 'no reading for' in blind.failure
    assert left >= 0.15 and left_blind >= 0.15
    assert abs(left_blind - left) < 0.03         # turned where the reading would have
    back, left_back = flight(45.0, 48.0)
    assert 'reckoned' not in back.failure and left_back >= 0.15


def test_a_wait_for_px4_does_not_stop_the_battery_clock():
    """
    The silence and the reckoning count the seconds a wait for PX4 took (Codex, PR 72).

    A battery of 3000 s, nothing to turn for. No vehicle state for 10 s from 20 s
    on, and no sample after 32 s. The mission takes the 10 s off its own clock; the
    battery's goes on: home for the silence 30 s after the last sample, not 40 s,
    and the charge reckoned 20 s after it is 20 s of drain lower, not 10.
    """
    plan = [Takeoff(5), GoTo(45, 0, 5)] + [Hover(60)] * 3 + [ReturnHome()]
    tick = _as_the_link(_draining(3000.0), 32.0, math.inf, gap_from=20.0, gap_for=10.0)
    m, v = Mission(plan, MissionConfig(max_speed=2.0)), FakeVehicle()
    events, kept = [], []

    def watch(i, mission, vehicle):
        tick(i, mission, vehicle)
        if not kept and vehicle.s.t >= 52.0:
            kept.append((mission.charge(vehicle.s), mission.battery, mission.drain(vehicle.s)))
    run(m, v, on_tick=watch, events=events)
    assert any('vehicle state back after 10.0 s' in e for _, e in events)
    home = [t for t, e in events if 'no battery reading for 30 s' in e]
    assert home and 61.0 <= home[0] <= 63.0, home          # the last sample by 32 s
    (charge, last, rate), = kept
    assert last - charge == pytest.approx(20.0 * rate, rel=0.05)
    assert m.phase == Phase.DONE and v.s.landed and math.hypot(v.s.x, v.s.y) < 0.6


def test_a_reading_that_stops_while_arming_sends_the_drone_home_from_its_first_point():
    """
    A flight whose reading stopped before it began has no flight without a budget.

    No sample after 0.5 s, before the drone is armed. The first form took only
    samples new in flight into its account: this flight had none, and flew its plan
    out with nothing asked (Codex, PR 72). Now the question is not whether an
    account was started but how old the last sample is, whenever it was received.
    """
    plan = [Takeoff(5), GoTo(45, 0, 5), Hover(60), Hover(60), ReturnHome()]
    tick = _as_the_link(_draining(600.0), 0.5, math.inf)
    m, v, events = Mission(plan, MissionConfig(max_speed=2.0)), FakeVehicle(), []
    run(m, v, on_tick=tick, events=events)
    assert m.failure and m.failure.startswith('no battery reading for 5 s and no rate')
    turned = [t for t, e in events if 'no battery reading' in e]
    assert turned[0] < 10.0 and (45, 0, 5) not in m.flown
    assert m.phase == Phase.DONE and v.s.landed and math.hypot(v.s.x, v.s.y) < 0.6
    assert tick.true >= 0.15


def test_a_rate_learnt_is_not_lost_to_a_sample_kept_through_a_wait():
    """
    A sample received during a wait for PX4, and none after, lowers no rate (Codex, PR 72).

    A battery of 200 s. No vehicle state from 36 to 46 s, and the last sample at
    42.2 s, in the wait: the mission is given it after. With the waits taken off the
    rates' times it fell back onto the samples before the wait, and the same from 6
    to 16 s with the last at 12.2 s fell onto the first: the rate went from 0.5% a
    second to battery_rate, a ninth, and the charge was kept 9% too high. Now every
    time is the link's, the rate reckoned with is the highest measured, and the
    early case has no rate yet and goes home.
    """
    plan = [Takeoff(5), GoTo(20, 0, 5), Hover(60), Hover(60), ReturnHome()]
    for gap, last, why in [(36.0, 42.2, 'no battery reading for 30 s'),
                           (6.0, 12.2, 'no battery reading for 5 s and no rate measured')]:
        tick = _as_the_link(_draining(200.0), last, math.inf, gap_from=gap, gap_for=10.0)
        m, v, rates = Mission(plan, MissionConfig(max_speed=2.0)), FakeVehicle(), []

        def watch(i, mission, vehicle):
            tick(i, mission, vehicle)
            if mission.failure is None and vehicle.s.connected and vehicle.s.t > gap + 10.5:
                rates.append((mission.drain(vehicle.s), mission.charge(vehicle.s) - tick.true))
        run(m, v, on_tick=watch)
        assert m.failure.startswith(why), m.failure
        if gap > 20.0:
            assert rates and tick.blind > 200
            assert all(r == pytest.approx(1 / 200.0, rel=0.01) for r, _ in rates)
            assert tick.over <= 0.002
        assert m.phase == Phase.DONE and v.s.landed and math.hypot(v.s.x, v.s.y) < 0.6
        assert tick.true >= 0.15


def test_the_charge_reported_is_the_one_the_drone_landed_with():
    """PX4's simulated battery is full again once disarmed: that is not what was left."""
    plan = [Takeoff(5), GoTo(30, 0, 5), ReturnHome()]
    drain = _draining(900.0)

    def tick(i, mission, vehicle):
        drain(i, mission, vehicle)
        if not vehicle.s.armed and mission.phase in (Phase.LAND, Phase.DONE):
            vehicle.s = replace(vehicle.s, battery=1.0)
    m, v = Mission(plan), FakeVehicle()
    run(m, v, on_tick=tick)
    assert m.phase == Phase.DONE and 0.9 < m.battery < 0.99 and m.battery_age < 0.2

    # A reading that stopped on the way home is not the charge landed with: its age
    # says so (Codex, PR 68).
    def silent(i, mission, vehicle):
        drain(i, mission, vehicle)
        if isinstance(mission.plan[mission.index], ReturnHome):
            vehicle.s = replace(vehicle.s, battery=math.nan)
    m, v = Mission(plan), FakeVehicle()
    run(m, v, on_tick=silent)
    assert m.phase == Phase.DONE and m.failure is None and m.battery_age > 10.0


def test_the_way_home_itself_is_not_given_up_for_the_battery():
    """Coming home over the takeoff point needs only the landing, not the trail again."""
    plan = [Takeoff(5), GoTo(30, 0, 5), GoTo(30, 30, 5), GoTo(0, 30, 5), ReturnHome()]
    m, v = Mission(plan), FakeVehicle()
    run(m, v, on_tick=_draining(230.0))
    assert m.failure is None and m.phase == Phase.DONE


def _stuck(index, north=None, east=None):
    """Keep the vehicle from going past north or east on plan[index], as an on_tick for run()."""
    def tick(i, mission, vehicle):
        if mission.index == index and mission.phase == Phase.RUNNING:
            s = vehicle.s
            vehicle.s = replace(s, x=s.x if north is None else min(s.x, north),
                                y=s.y if east is None else min(s.y, east))
    return tick


def test_a_leg_that_times_out_holds_then_goes_back_the_way_it_came():
    """
    Stuck half way along a leg: hold there, then back along the legs flown, and land at home.

    It used to land where it was stuck: in Gazebo (row_middle) that was on a roof.
    """
    plan = [Takeoff(5), GoTo(20, 0, 5), GoTo(20, 20, 5), ReturnHome()]
    m = Mission(plan, MissionConfig(leg_timeout=1.0, handover_wait=2.0))
    v, events, held = FakeVehicle(), [], []
    stuck = _stuck(2, east=10.0)

    def tick(i, mission, vehicle):
        stuck(i, mission, vehicle)
        if mission.phase == Phase.HOLD:          # the setpoint sent on the last step
            held.append(len(vehicle.setpoints) - 1)
    phases = run(m, v, on_tick=tick, events=events)
    assert m.failure == 'skill 3 timed out'
    assert phases == [Phase.WAIT_READY, Phase.PRESTREAM, Phase.ARMING, Phase.RUNNING,
                      Phase.HOLD, Phase.RUNNING, Phase.LAND, Phase.DONE]
    assert len(held) * DT == pytest.approx(2.0, abs=0.2)      # waited for the pilot first
    since = v.setpoints[held[0]:]
    # Held where it was stuck, no longer pressing on to the leg's end (y=20)
    assert all(math.hypot(sp.x - 20, sp.y - 10) < 0.6 for sp in since[:len(held)])
    assert max(sp.y for sp in since) < 10.6
    back = [(g.north, g.east, g.altitude) for g in m.plan[3:] if isinstance(g, GoTo)]
    assert back == [(20, 0, 5), (0, 0, 5)]                  # along the leg first
    assert isinstance(m.plan[-1], Land)
    first = [sp.yaw for sp in since[len(held):] if sp.x > 19.9 and sp.y > 0.5]
    assert first[-1] == pytest.approx(-math.pi / 2)         # facing the way back, once turned
    assert math.hypot(v.s.x, v.s.y) < 0.6 and v.s.landed    # down where it took off
    assert any('back the way it came, 2 leg(s) and 30 m' in e for _, e in events)


def test_a_leg_that_times_out_on_the_way_back_lands_where_it_is():
    """No other way is left: it does not hold and go back again."""
    plan = [Takeoff(5), GoTo(20, 0, 5), GoTo(20, 20, 5), ReturnHome()]
    m = Mission(plan, MissionConfig(leg_timeout=1.0, handover_wait=1.0))
    v, events = FakeVehicle(), []
    there = _stuck(2, east=10.0)

    def tick(i, mission, vehicle):
        there(i, mission, vehicle)
        if mission.index == 4 and mission.phase == Phase.RUNNING:   # the last leg back
            vehicle.s = replace(vehicle.s, x=max(vehicle.s.x, 12.0))
    phases = run(m, v, on_tick=tick, events=events)
    assert phases.count(Phase.HOLD) == 1
    assert Phase.BRAKE in phases and m.phase == Phase.DONE
    assert m.failure == 'skill 3 timed out'                 # the first reason stays
    assert any('skill 5 timed out on the way back: landing where it is' in e
               for _, e in events)
    assert v.s.x == pytest.approx(12.0, abs=0.6) and v.s.landed


def test_a_leg_can_be_timed_out_in_simulation():
    """MissionConfig.time_out_at_leg times that leg out halfway; a turn is not a leg."""
    plan = [Takeoff(5), GoTo(20, 0, 5), GoTo(20, 0, 5, look_at=(20, 10)), GoTo(20, 20, 5),
            ReturnHome()]
    m = Mission(plan, MissionConfig(handover_wait=1.0, time_out_at_leg=2))
    v, events = FakeVehicle(), []
    phases = run(m, v, events=events)
    assert m.failure == 'skill 4 timed out (for a test: leg 2, MissionConfig.time_out_at_leg)'
    assert Phase.HOLD in phases and m.phase == Phase.DONE
    first = m.plan[4]
    assert (first.north, first.east, first.altitude) == (20, 0, 5)   # back along the leg
    assert max(sp.y for sp in v.setpoints) == pytest.approx(10, abs=1.0)   # halfway along
    assert math.hypot(v.s.x, v.s.y) < 0.6 and v.s.landed


def test_a_leg_that_times_out_where_it_began_goes_back_as_from_there():
    """Held within the arrival tolerance of the last point flown: no turn from the offset."""
    plan = [Takeoff(5), GoTo(10, 0, 5), GoTo(10, 0, 9), GoTo(10, 3, 9), ReturnHome()]
    m = Mission(plan, MissionConfig(leg_timeout=1.0, handover_wait=1.0))
    v, events = FakeVehicle(), []
    run(m, v, on_tick=_stuck(3, east=0.3), events=events)
    assert m.failure == 'skill 4 timed out' and m.phase == Phase.DONE
    back = [(g.north, g.east, g.altitude) for g in m.plan[4:] if isinstance(g, GoTo)]
    assert back == [(10, 0, 5), (0, 0, 5)]                   # straight down first
    assert m.plan[4].look_at == (10, 0)                       # facing kept, as it was
    assert any('2 leg(s) and 14 m' in e for _, e in events)
    assert waypoints_from_flat([1, 2, 3, 4, 5, 6]) == ((1, 2, 3), (4, 5, 6))
    with pytest.raises(ValueError):
        waypoints_from_flat([1, 2])


def test_local_frame_uses_map_coordinates():
    # Vehicle starts at local (6, 0); the plan names absolute map positions.
    m = Mission([Takeoff(5), GoTo(6, 3, 5), ReturnHome()], frame='local', start=(6.0, 0.0))
    v = FakeVehicle()
    v.s = replace(v.s, x=6.0, y=0.0)
    run(m, v)
    assert m.phase == Phase.DONE
    assert any(sp.y == pytest.approx(3.0) and sp.x == pytest.approx(6.0) for sp in v.setpoints)
    assert (v.s.x, v.s.y) == pytest.approx((6.0, 0.0), abs=0.5)    # home = takeoff point


def test_local_frame_aborts_if_vehicle_moved_since_check():
    m = Mission([Takeoff(5), Land()], frame='local', start=(0.0, 0.0))
    v = FakeVehicle()
    v.s = replace(v.s, x=8.0)
    run(m, v)
    assert m.phase == Phase.ABORTED and 'not at the start' in m.failure


# -- Scan and Decide (M2) ------------------------------------------------------

def test_scan_is_requested_when_still_and_logged():
    m = Mission([Takeoff(5), Scan('corner 1'), Land()])
    asked = []
    v = FakeVehicle()
    for _ in range(5000):
        out = m.step(v.s)
        if out.scan:
            asked.append(out.scan)
            m.scan_done(True)
        v.apply(out)
        if m.finished:
            break
    assert asked == ['corner 1'] and m.scans == [('corner 1', True)]
    assert m.phase == Phase.DONE


def test_a_scan_never_quite_still_is_taken_anyway_instead_of_landing():
    # Gazebo's x500 bobs at about the threshold while it hovers. Gazebo 中的 x500
    # 悬停时上下晃动的速度就在门限附近。
    m = Mission([Takeoff(5), Scan('bobbing'), Land()])
    cfg = MissionConfig()
    v = FakeVehicle()
    events, asked = [], None
    for i in range(5000):
        out = m.step(v.s)
        events += out.events
        if out.scan:
            asked = v.s.t
            m.scan_done(True)
        v.apply(out)
        if isinstance(m.plan[m.index], Scan):
            v.s = replace(v.s, speed=0.2)
        if m.finished:
            break
    assert m.phase == Phase.DONE and m.scans == [('bobbing', True)]
    assert any('not still after 10 s, scanning anyway' in e for e in events)
    assert asked is not None and asked > cfg.scan_settle_timeout


def _run_with_decision(plan, answer, limits=None, config=MissionConfig()):
    """Fly plan; when Decide asks, answer with answer(mission) -> (skills, limits)."""
    from wukong_flight.skills import Limits
    m = Mission(plan, config, limits or Limits())
    v = FakeVehicle()
    for _ in range(20000):
        out = m.step(v.s)
        if out.decide and answer is not None:
            skills, new_limits = answer(m)
            m.decide_done(skills, new_limits)
        v.apply(out)
        if m.finished:
            break
    return m, v


def test_decide_inserts_checked_skills_before_the_rest():
    m, v = _run_with_decision(
        [Takeoff(5), Decide('after survey'), ReturnHome()],
        lambda m: ([GoTo(8, 0, 5), TakePhoto('x')], None))
    assert m.phase == Phase.DONE
    assert [type(s).__name__ for s in m.plan] == [
        'Takeoff', 'Decide', 'GoTo', 'TakePhoto', 'ReturnHome']
    assert m.decisions == [('after survey', True, [])]
    assert any(sp.x == pytest.approx(8.0) for sp in v.setpoints)


def test_decide_rejects_skills_that_fail_the_check_and_goes_on():
    from wukong_flight.skills import Box, Limits
    wall = Box(5, 7, -5, 5, 10, 'wall')
    m, v = _run_with_decision(
        [Takeoff(5), Decide('d'), ReturnHome()],
        lambda m: ([GoTo(12, 0, 5)], None),          # straight through the wall
        limits=Limits(no_fly=(wall,)))
    assert m.phase == Phase.DONE
    label, ok, errors = m.decisions[0]
    assert not ok and any('no-fly box wall' in e for e in errors)
    assert max(sp.x for sp in v.setpoints) < 1.0       # never went north


def test_a_leg_both_plans_share_and_the_latest_map_blocks_is_not_flown():
    """
    Rejected, and the rest of the old plan fails on the new limits too: hover, then go back.

    row_end at 10 m in Gazebo: a decision's way home was rejected for a leg
    now within the margin of a corner seen since, and the old plan flew the
    same leg.
    """
    from wukong_flight.skills import Box, Limits
    wall = Box(5, 7, -5, 5, 10, 'corner seen since')
    m = Mission([Takeoff(5), Decide('d'), GoTo(12, 0, 5), ReturnHome()],
                MissionConfig(handover_wait=2.0), Limits())
    v = FakeVehicle()
    phases = []
    for _ in range(20000):
        out = m.step(v.s)
        if out.decide:
            m.decide_done([GoTo(12, 0, 5), ReturnHome()], Limits(no_fly=(wall,)))
        v.apply(out)
        phases.append(m.phase)
        if m.finished:
            break
    assert not m.decisions[0][1]
    assert Phase.HOLD in phases and m.phase == Phase.DONE
    assert 'the rest of the plan fails it on the latest map' in m.failure
    assert max(sp.x for sp in v.setpoints) < 1.0       # never went north
    held = phases.count(Phase.HOLD) * DT
    assert held == pytest.approx(2.0, abs=0.2)          # waited for the pilot first


def _fly_to_a_hold(plan, answer, limits, config):
    """
    Fly plan, answering each decision with answer().

    Return the mission, the vehicle, the phases and the number of setpoints sent
    before the hold ended.
    """
    m = Mission(plan, config, Limits())
    v = FakeVehicle()
    phases, back_at = [], None
    for _ in range(40000):
        out = m.step(v.s)
        if out.decide:
            m.decide_done(answer, limits)
        if phases and phases[-1] == Phase.HOLD and m.phase != Phase.HOLD:
            back_at = len(v.setpoints)
        v.apply(out)
        phases.append(m.phase)
        if m.finished:
            break
    return m, v, phases, back_at


def test_a_hold_nobody_takes_over_goes_back_the_way_it_came():
    """
    After the wait, back through the points flown, a loop left out, and land where it took off.

    It used to land where it held: in Gazebo (the owner's scene) that was on the roof.
    """
    from wukong_flight.skills import Box
    seen_since = Box(28, 32, 18, 22, 10, 'seen since')    # round the next point
    plan = [Takeoff(5), GoTo(10, 0, 5), GoTo(10, 10, 8), GoTo(20, 10, 8), GoTo(10, 10, 8),
            GoTo(20, 20, 8), Decide('d'), GoTo(30, 20, 8), ReturnHome()]
    m, v, phases, back_at = _fly_to_a_hold(plan, [GoTo(30, 20, 8), ReturnHome()],
                                           Limits(no_fly=(seen_since,)),
                                           MissionConfig(handover_wait=2.0))
    assert 'the rest of the plan fails it on the latest map' in m.failure
    assert m.phase == Phase.DONE
    held = phases.count(Phase.HOLD) * DT
    assert held == pytest.approx(2.0, abs=0.2)          # waited for the pilot first
    back = [(g.north, g.east, g.altitude) for g in m.plan[m.plan.index(Decide('d')) + 1:]
            if isinstance(g, GoTo)]
    assert back == [(10, 10, 8), (10, 0, 5), (0, 0, 5)]   # (20, 10) was a loop
    assert isinstance(m.plan[-1], Land)
    after = v.setpoints[back_at:]
    assert max(sp.x for sp in after) < 20.5
    # Each leg faces the way it goes: the first one south-west, the second west.
    southwest = [sp.yaw == pytest.approx(math.atan2(-1.0, -1.0)) for sp in after]
    west = [sp.yaw == pytest.approx(-math.pi / 2) for sp in after]
    assert 0 <= southwest.index(True) < west.index(True)
    assert math.hypot(v.s.x, v.s.y) < 0.6 and v.s.landed      # down where it took off


@pytest.mark.parametrize('flown, back', [
    # The owner's scene: down to 2 m for the overview, up to 14.9 m, out over the house.
    ([(0, 0, 6), (0, 0, 2), (-0.4, -0.4, 14.9), (-5.1, -3.1, 14.9), (-11.8, -7, 11.3)],
     [(-5.1, -3.1, 14.9), (-0.4, -0.4, 14.9), (0, 0, 2)]),
    ([(0, 0, 6), (0, 0, 2)], []),                       # above the takeoff point already
    ([(0, 0, 6), (5, 0, 6), (5, 0, 9), (5, 0, 6), (8, 0, 6)], [(5, 0, 6), (0, 0, 6)]),
])
def test_the_way_back_keeps_to_legs_flown(flown, back):
    m = Mission(square())
    m.flown = flown
    assert m._way_back() == back


def test_a_hold_can_be_asked_for_at_a_decision_in_simulation():
    """MissionConfig.hold_at_decision holds at that decision, though its plan passes."""
    plan = [Takeoff(5), Decide('first'), GoTo(10, 0, 5), Decide('second'), GoTo(10, 10, 5),
            ReturnHome()]
    m, v, phases, _ = _fly_to_a_hold(plan, [Hover(0.1)], None,
                                     MissionConfig(handover_wait=1.0, hold_at_decision=2))
    assert [ok for _, ok, _ in m.decisions] == [True, False]
    assert 'held for a test (decision 2' in m.failure
    assert Phase.HOLD in phases and m.phase == Phase.DONE
    assert max(sp.y for sp in v.setpoints) < 0.5         # never went on east
    assert math.hypot(v.s.x, v.s.y) < 0.6 and v.s.landed


def test_a_rejected_decision_goes_on_with_a_rest_that_passes_on_the_new_limits():
    from wukong_flight.skills import Box, Limits
    wall = Box(5, 7, -5, 5, 10, 'wall')
    m, v = _run_with_decision(
        [Takeoff(5), Decide('d'), GoTo(0, 3, 5), ReturnHome()],
        lambda m: ([GoTo(12, 0, 5), ReturnHome()], Limits(no_fly=(wall,))))
    assert not m.decisions[0][1] and m.phase == Phase.DONE and not m.failure
    assert m.limits.no_fly == (wall,)                   # the latest map from now on
    assert any(sp.y == pytest.approx(3.0) for sp in v.setpoints)


def test_decide_can_replace_limits_with_measured_ones():
    from wukong_flight.skills import Box, Cylinder, Limits
    rough = Cylinder((15, 0), 9, 8, 'rough house')      # too big to get close
    precise = Box(11, 19, -5, 5, 5.3, 'house')
    viewpoint = [GoTo(6.5, 0, 4.5, look_at=(11, 0)), TakePhoto('gutter')]
    # With the rough zone the viewpoint (8.5 m from its centre) is rejected...
    m, _ = _run_with_decision([Takeoff(4.5), Decide('d'), ReturnHome()],
                              lambda m: (viewpoint, None), limits=Limits(no_fly=(rough,)))
    assert not m.decisions[0][1]
    # ...with the measured box it is fine.
    m, _ = _run_with_decision([Takeoff(4.5), Decide('d'), ReturnHome()],
                              lambda m: (viewpoint, Limits(no_fly=(precise,))),
                              limits=Limits(no_fly=(rough,)))
    assert m.decisions[0][1] and m.limits.no_fly == (precise,)
    assert m.phase == Phase.DONE


def test_decide_timeout_goes_on_with_the_plan():
    m, _ = _run_with_decision([Takeoff(5), Decide('slow'), ReturnHome()], None,
                              config=MissionConfig(decide_timeout=0.5))
    assert m.phase == Phase.DONE
    assert m.decisions == [('slow', False, ['timed out'])]


def test_decide_with_nothing_to_add():
    m, _ = _run_with_decision([Takeoff(5), Decide('d'), ReturnHome()], lambda m: (None, None))
    assert m.phase == Phase.DONE and m.decisions[0][1] is False


def test_decide_with_own_way_home_replaces_the_rest():
    from wukong_flight.skills import Box, Limits
    wall = Box(5, 7, -5, 5, 10, 'wall')            # between home and the far side
    lim = Limits(no_fly=(wall,))
    # Go round the wall to the far side and back the same way: the decision
    # brings its own route home, so the straight ReturnHome is replaced.
    around = [GoTo(0, 8, 5), GoTo(12, 8, 5), GoTo(12, 0, 5), TakePhoto('far side'),
              GoTo(12, 8, 5), GoTo(0, 8, 5), GoTo(0, 0, 5), ReturnHome()]
    m, v = _run_with_decision([Takeoff(5), Decide('d'), ReturnHome()],
                              lambda m: (around, None), limits=lim)
    assert m.decisions[0][1] and m.phase == Phase.DONE
    assert any(sp.x == pytest.approx(12.0) for sp in v.setpoints)
    # The same skills without the way back would end on the far side, and the
    # straight ReturnHome from there crosses the wall: rejected.
    m, _ = _run_with_decision([Takeoff(5), Decide('d'), ReturnHome()],
                              lambda m: (around[:4], None), limits=lim)
    assert not m.decisions[0][1]


def test_losing_contact_in_flight_is_not_taken_for_a_disarm():
    # Px4Link reports connected=False with armed/offboard False when messages stop.
    m = Mission([Takeoff(5), GoTo(45, 0, 5), Land()], MissionConfig(lost_wait=3.0))
    v = FakeVehicle()
    since = []

    def silence(i, mission, vehicle):
        if mission.index == 1 and mission.phase == Phase.RUNNING:
            since.append(vehicle.s.t)
            vehicle.s = VehicleState(t=vehicle.s.t, connected=False, position_valid=False)
    events = []
    phases = run(m, v, max_ticks=700, on_tick=silence, events=events)
    # Handled as lost contact (the landing path), not as a disarm (giving up),
    # and the defaults of a silent link (disarmed, landed) are not taken for a landing.
    assert Phase.ABORTED not in phases and Phase.DONE not in phases
    assert m.phase == Phase.LAND and 'lost vehicle state' in m.failure
    assert v.commands.count(Command.LAND) >= 5      # keeps asking PX4 to land
    # Only after lost_wait: until then it holds the last setpoint.
    landed_at = next(t for t, e in events if 'lost vehicle state' in e)
    assert landed_at - since[0] == pytest.approx(3.0, abs=0.1)
    assert Phase.BRAKE not in phases


def test_landing_completes_when_contact_returns():
    m = Mission([Takeoff(5), GoTo(45, 0, 5), Land()])
    v = FakeVehicle()
    silent = []

    def silence(i, mission, vehicle):
        if mission.index == 1 and mission.phase == Phase.RUNNING:
            silent.append(vehicle.s)
            vehicle.s = VehicleState(t=vehicle.s.t, connected=False, position_valid=False)
        elif mission.phase == Phase.LAND and silent and len(silent) < 50:
            silent.append(None)
        elif silent and not vehicle.s.connected:          # messages arrive again
            real = next(x for x in silent if x is not None)
            vehicle.s = replace(real, t=vehicle.s.t, landing=True, offboard=False)
    run(m, v, on_tick=silence)
    assert m.phase == Phase.DONE and m.failure      # landed, but the plan was cut short


def test_silent_landing_gives_up_after_lost_timeout():
    m = Mission([Takeoff(5), GoTo(45, 0, 5), Land()],
                MissionConfig(lost_wait=1.0, lost_timeout=3.0))
    v = FakeVehicle()

    def silence(i, mission, vehicle):
        if mission.index == 1:
            vehicle.s = VehicleState(t=vehicle.s.t, connected=False, position_valid=False)
    run(m, v, max_ticks=800, on_tick=silence)
    assert m.phase == Phase.ABORTED and 'PX4 failsafe' in m.failure


def test_short_gap_in_messages_holds_and_flies_on():
    m = Mission([Takeoff(5), GoTo(45, 0, 5), Land()])
    v = FakeVehicle()
    gap = []

    def hiccup(i, mission, vehicle):
        if mission.index == 1 and vehicle.s.x > 10 and len(gap) < 5:   # 0.5 s of silence
            gap.append(vehicle.s)
            vehicle.s = replace(vehicle.s, connected=False, position_valid=False)
        elif len(gap) == 5 and not vehicle.s.connected:
            vehicle.s = replace(vehicle.s, connected=True, position_valid=True)
    phases = run(m, v, on_tick=hiccup)
    assert len(gap) == 5
    assert m.phase == Phase.DONE and m.failure is None and Phase.BRAKE not in phases
    assert v.s.x == pytest.approx(45, abs=1.0)


def _pause(seconds, when, resume=None):
    """
    Pause the simulation, as an on_tick for run().

    Once when(mission, vehicle), PX4 falls silent and the vehicle stays where it was
    for this long, as when the whole simulation pauses; then the state it had comes
    back, changed by resume(state) if given.
    """
    held = []

    def tick(i, mission, vehicle):
        if not held and when(mission, vehicle):
            held.append(vehicle.s)
        if held and vehicle.s.t - held[0].t < seconds - 1e-9:
            vehicle.s = VehicleState(t=vehicle.s.t, connected=False, position_valid=False)
        elif held and not vehicle.s.connected:
            back = replace(held[0], t=vehicle.s.t)
            vehicle.s = resume(back) if resume else back
    tick.held = held
    return tick


def test_a_paused_simulation_is_waited_out_and_the_flight_goes_on():
    # 2026-12-13: the virtual machine stalled, PX4 and Gazebo with it, the node
    # heard nothing for 3.3 s and landed on a roof. Hover on the last setpoint and
    # fly on; the pause is off the leg's clock (10 s here, the leg's limit 20 s).
    m = Mission([Takeoff(5), GoTo(45, 0, 5), Land()], MissionConfig(leg_timeout=5.0))
    v = FakeVehicle()
    pause = _pause(10.0, lambda m, v: m.index == 1 and v.s.x > 10)
    events = []
    phases = run(m, v, on_tick=pause, events=events)
    assert pause.held
    assert m.phase == Phase.DONE and m.failure is None
    assert phases == [Phase.WAIT_READY, Phase.PRESTREAM, Phase.ARMING, Phase.RUNNING,
                      Phase.LAND, Phase.DONE]
    assert v.s.x == pytest.approx(45, abs=1.0)
    assert any(e == 'vehicle state back after 10.0 s' for _, e in events)


def test_the_setpoint_stays_put_while_px4_is_silent():
    m = Mission([Takeoff(5), GoTo(45, 0, 5), Land()])
    v = FakeVehicle()
    pause = _pause(5.0, lambda m, v: m.index == 1 and v.s.x > 10)
    seen = []

    def watch(i, mission, vehicle):
        pause(i, mission, vehicle)
        if not vehicle.s.connected:
            seen.append(len(vehicle.setpoints))
    run(m, v, on_tick=watch)
    during = v.setpoints[seen[0]:seen[-1] + 1]
    assert len(during) > 90 and len(set(during)) == 1


def test_a_photo_asked_before_a_pause_does_not_time_out_for_it():
    m = Mission([Takeoff(5), GoTo(10, 0, 5), TakePhoto('p'), Land()])
    v = FakeVehicle()
    asked = []
    pause = _pause(8.0, lambda m, v: bool(asked))         # photo_timeout is 5 s

    def shoot(label, mission, vehicle):
        asked.append(vehicle.s.t)

    def tick(i, mission, vehicle):
        pause(i, mission, vehicle)
        if asked and vehicle.s.connected and vehicle.s.t - asked[0] > 9.0:
            mission.photo_done(True)
    events = []
    run(m, v, on_tick=tick, on_photo=shoot, events=events)
    assert m.phase == Phase.DONE and m.photos == [('p', True)]
    assert len(asked) == 1                                # not asked again
    assert not any('asking again' in e or 'timed out' in e for _, e in events)


def test_a_pause_past_lost_wait_lands_once_px4_runs_again():
    # Gazebo, 2026-12-14: paused 40 s, the mission went to land at 30 s; PX4,
    # heard again at 40 s still in offboard, was given up on within 0.1 s, its
    # 10 s to switch to landing counted from 30 s. They count from 40 s now.
    m = Mission([Takeoff(5), GoTo(45, 0, 5), Land()], MissionConfig(lost_wait=3.0))
    v = FakeVehicle()
    pause = _pause(15.0, lambda m, v: m.index == 1 and v.s.x > 10)  # land at 3 s
    events = []
    phases = run(m, v, on_tick=pause, events=events)
    assert Phase.LAND in phases and Phase.ABORTED not in phases
    assert m.phase == Phase.DONE and 'lost vehicle state' in m.failure
    assert v.s.x == pytest.approx(pause.held[0].x, abs=0.5)        # where it was
    assert any(e == 'vehicle state back after 15.0 s' for _, e in events)


def test_px4_in_charge_after_a_pause_is_left_in_charge():
    # Heard again out of offboard (its failsafe, or a pilot, took over meanwhile):
    # never fight it. 恢复后已不在 offboard：不要抢回控制权。
    m = Mission([Takeoff(5), GoTo(45, 0, 5), Land()])
    v = FakeVehicle()
    pause = _pause(5.0, lambda m, v: m.index == 1 and v.s.x > 10,
                   resume=lambda s: replace(s, offboard=False))
    run(m, v, on_tick=pause)
    assert m.phase == Phase.ABORTED and 'left offboard' in m.failure


def test_no_valid_position_still_lands_after_the_grace():
    # PX4 heard, but with no position: nothing to hover on, land.
    m = Mission([Takeoff(5), GoTo(45, 0, 5), Land()])
    v = FakeVehicle()
    since = []

    def lose(i, mission, vehicle):
        if mission.index == 1 and vehicle.s.x > 10:
            since.append(vehicle.s.t)
            vehicle.s = replace(vehicle.s, position_valid=False)
    events = []
    run(m, v, max_ticks=600, on_tick=lose, events=events)
    landed_at = next(t for t, e in events if 'lost vehicle state' in e)
    assert landed_at - since[0] == pytest.approx(1.0, abs=0.1)


def test_hold_position_is_the_target_not_the_hovering_vehicle():
    # In-flight decisions are checked from the target, so they are planned from it.
    m = Mission([Takeoff(5), GoTo(10, 0, 5), Hover(1), Land()])
    v = FakeVehicle()
    seen = []

    def drift(i, mission, vehicle):
        if mission.index == 2 and not seen:
            vehicle.s = replace(vehicle.s, x=vehicle.s.x + 0.4)    # within tolerance
            seen.append((mission.plan_position(vehicle.s), mission.hold_position(vehicle.s)))
    run(m, v, on_tick=drift)
    actual, hold = seen[0]
    assert hold == pytest.approx((10.0, 0.0, 5.0))
    assert actual[0] == pytest.approx(10.4, abs=0.05)


def test_a_photo_is_pending_only_while_the_mission_waits_for_it():
    # After a timeout the mission goes on: a frame arriving then is not that photo.
    # 超时后任务继续往下走：之后才到的画面不是这张照片。
    m = Mission([Takeoff(5), TakePhoto('late'), TakePhoto('next'), Land()],
                MissionConfig(photo_timeout=0.5))
    v = FakeVehicle()
    seen = []
    for _ in range(3000):
        out = m.step(v.s)
        if out.photo is not None:
            seen.append((out.photo, m.photo_pending(out.photo), m.photo_pending('other')))
            if out.photo == 'next':
                m.photo_done(True)
        v.apply(out)
        if m.finished:
            break
    assert seen[0] == ('late', True, False)
    assert not m.photo_pending('late')
    assert m.photos == [('late', False), ('next', True)]


def test_a_scan_is_pending_only_while_the_mission_waits_for_it():
    # Gazebo, the owner's scene (2026-12-09): a scan that timed out ended as the
    # decision after it waited, and its answer was taken for the decision's.
    # 超时的扫描在下一个决策等待时才结束，它的回答被当成了决策的回答。
    m = Mission([Takeoff(5), Scan('way check'), Decide('next'), Land()],
                MissionConfig(photo_timeout=0.5, decide_timeout=5.0))
    v = FakeVehicle()
    seen = []
    for _ in range(3000):
        out = m.step(v.s)
        if out.scan is not None:
            seen.append((m.scan_pending(out.scan), m.scan_pending('other')))
        if out.decide is not None:
            assert not m.scan_pending('way check')
            m.decide_done(None, why='nothing')
        v.apply(out)
        if m.finished:
            break
    assert seen == [(True, False)]
    assert m.scans == [('way check', False)]
    assert m.decisions[0][:2] == ('next', False)


def test_the_node_answers_a_scan_only_while_the_mission_waits_for_it():
    from types import SimpleNamespace
    from wukong_flight.mission_node import MissionNode

    class Mission:
        def __init__(self):
            self.waiting, self.answers = True, []

        def scan_pending(self, label):
            return self.waiting and label == 'way check'

        def scan_done(self, ok=True):
            self.answers.append(ok)

    warned, calls = [], []
    node = SimpleNamespace(mission=Mission(), _pose=lambda state: (0.0, 0.0, 5.0, 0.0),
                           on_scan=lambda label, pose, done: calls.append(done),
                           get_logger=lambda: SimpleNamespace(warn=warned.append))
    MissionNode._scan(node, 'way check', None)
    calls[0](True)
    node.mission.waiting = False                 # timed out: the mission went on
    MissionNode._scan(node, 'way check', None)
    calls[1](True)
    assert node.mission.answers == [True] and len(warned) == 1


def test_the_camera_is_warned_of_a_photo_before_it_is_asked_for():
    m = Mission([Takeoff(5), GoTo(5, 0, 5, look_at=(15, 0)),
                 TakePhoto('from above', gimbal_pitch=-80.0), ReturnHome()])
    v = FakeVehicle()
    v.s = replace(v.s, gimbal_pitch=math.radians(-80), gimbal_roll=0.0)
    soon, asked = [], None
    for i in range(3000):
        out = m.step(v.s)
        if out.photo_soon is not None:
            soon.append((i, out.photo_soon))
        if out.photo is not None and asked is None:
            asked = i
            m.photo_done(True)
        v.apply(out)
        if m.finished:
            break
    assert soon and soon[0][1] is True and soon[0][0] < asked


def test_a_photo_with_no_frame_is_asked_for_once_more_before_giving_up():
    m = Mission([Takeoff(5), TakePhoto('slow'), Land()],
                MissionConfig(photo_timeout=0.5, photo_retries=1))
    v = FakeVehicle()
    asked = []
    for _ in range(3000):
        out = m.step(v.s)
        if out.photo is not None:
            asked.append(out.photo)
            if len(asked) == 2:
                m.photo_done(True)               # the second request is answered
        v.apply(out)
        if m.finished:
            break
    assert asked == ['slow', 'slow'] and m.photos == [('slow', True)]


def test_mission_keeps_the_points_flown_and_checks_decisions_with_them():
    """
    A way home back along a leg flown passes a margin of the site prior that came over it.

    Placed again, the owner's site prior closed the way home along a leg flown 4.3 m
    from a neighbour's chimney (Gazebo, 2026-12-10). A way not flown still fails.
    """
    from wukong_flight.skills import HeightField, Limits

    def prior(on=True):
        chimney = HeightField((5.0, 3.0), 0.5, {(0, 0): 8.9}, 'trees and the rest',
                              margin=4.75, prior=on)
        return Limits(no_fly=(chimney,))

    plan = [Takeoff(5), GoTo(10, 0, 5), Decide('d'), ReturnHome()]
    m, _ = _run_with_decision(plan, lambda m: ([GoTo(0, 0, 5), ReturnHome()], prior()))
    assert m.flown[:2] == [(0.0, 0.0, 5), (10, 0, 5)]
    assert m.decisions[0] == ('d', True, []) and m.phase == Phase.DONE
    # The same zone measured since: its margin does not hold against the leg flown either
    # (check_plan). A way back 1 m off the leg flown: refused.
    m, _ = _run_with_decision(plan, lambda m: ([GoTo(0, 0, 5), ReturnHome()], prior(False)))
    assert m.decisions[0] == ('d', True, []) and m.phase == Phase.DONE
    m, _ = _run_with_decision(plan, lambda m: ([GoTo(10, 1, 5), GoTo(0, 1, 5), ReturnHome()],
                                               prior()))
    assert not m.decisions[0][1]


def test_a_drop_is_told_on_time_while_px4_is_not_heard():
    """
    The suspicion's two seconds run out in a gap in the vehicle state: told then.

    Acted on once PX4 is heard again. Found by the random plans above: the time without
    a state read as time on the ground, and the drop was told when the gap ended.
    """
    def dropping(i, mission, vehicle):
        whole(i, mission, vehicle)
        if vehicle.s.t >= 20.0 - 1e-9:
            vehicle.s = replace(vehicle.s, battery=vehicle.s.battery - 0.5)
    whole = _draining(900.0)
    link = _as_the_link(dropping, gap_from=20.5, gap_for=6.0)
    m, v = Mission([Takeoff(5), GoTo(30, 0, 5), Hover(60), ReturnHome()]), FakeVehicle()
    events = []
    run(m, v, on_tick=link, events=events)
    suspect = next(t for t, c in link.samples if c < 60.0)
    assert 20.0 <= suspect < 20.5
    assert m.drop.confirmed == pytest.approx(suspect + 2.0, abs=DT + 1e-6)
    begun = next(t for t, e in events if e.startswith('-> emergency'))
    assert 26.4 < begun < 26.6 and v.s.landed


# -- the budget against figures worked out by hand (docs/designs/sudden-battery-drop.md, 6.2) ---

_SNAPSHOTS = [('continuing', 92.0, 0.41), ('just held', 88.0, 0.40), ('held 20 s', 68.0, 0.35),
              ('short legs', 100.0, 0.43), ('high up', 102.0, 0.435)]


def _snapshot(kind, reading):
    """
    Return the mission and its vehicle at one of the snapshots, on a steady 0.25% a second.

    Heading north, 4 m up, 36 m out on the leg from 30 to 45 m, only 0 and 30 reached; or
    held there, the leg having timed out. Short legs: 0, 30, 33 and 31 reached, held at 34
    on the leg to 37. High up: the leg from 30 to 45 m at 22 m, straight up from 4 m at 30.
    21 samples a second apart end now at reading.
    """
    way = {'short legs': [(30, 4), (33, 4), (31, 4), (37, 4)],
           'high up': [(30, 4), (30, 22), (45, 22)]}.get(kind, [(30, 4), (45, 4)])
    plan = [Takeoff(4)] + [GoTo(n, 0, alt, look_at=(n + 10, 0)) for n, alt in way]
    plan += [Hover(30), ReturnHome()]
    m = Mission(plan, MissionConfig(leg_timeout=1e6 if kind == 'continuing' else 5.0))
    v, held, waited = FakeVehicle(), None, 20.0 if kind == 'held 20 s' else 0.0
    v.s, stop = replace(v.s, heading=0.0), 34.0 if kind == 'short legs' else 36.0
    for _ in range(4000):
        if m.index == len(way) and v.s.x >= stop:
            v.s = replace(v.s, x=stop, speed=0.0)
        if m.phase == Phase.HOLD and held is None:
            held = v.s.t - DT                  # the step that began the hold
        if held is not None and v.s.t >= held + waited - 1e-9:
            v.s = replace(v.s, t=held + waited)
            break
        if kind == 'continuing' and m.index == 2 and v.s.x == stop:
            break
        v.s = replace(v.s, battery=1.0, battery_t=float(math.floor(v.s.t + 1e-9)))
        v.apply(m.step(v.s))
    else:
        raise AssertionError('never got there')
    now = v.s.t
    m._reading = ChargeReading(m.config.battery_rate, m.config.battery_measure,
                               m.config.battery_window)
    for k in range(20, -1, -1):
        m._reading.take(now - k, reading + 0.0025 * k, True)
    m._clock = now
    v.s = replace(v.s, battery=reading, battery_t=now)
    return m, v


def _budget_wrong(kind, seconds, line):
    """Return what of a snapshot's figures and of its two decisions the mission has wrong."""
    wrong = []
    for reading, turns in ((line - 0.001, True), (line + 0.001, False)):
        m, v = _snapshot(kind, reading)
        phase, index, last = m.phase, m.index, m.flown[-1]
        need, took = m.battery_needed(replace(v.s, t=v.s.t - m._waited))
        if abs(took - seconds) > 1e-6 or abs(need - 0.0025 * seconds) > 1e-9:
            wrong.append(f'cost {took:.3f} s, {100 * need:.3f}%')
        print(f'{kind}, {100 * reading:.1f}%: {took:.2f} s and {100 * need:.2f}% '
              f'(by hand {seconds:g} s and {0.25 * seconds:g}%), '
              f'to turn {"now" if turns else "not yet"}')
        m.step(v.s)
        back = [(g.north, g.east, g.altitude) for g in m.plan[m.index:] if isinstance(g, GoTo)]
        if turns and not (m.backing_out and back[0] == last):
            wrong.append(f'at {100 * reading:.1f}% it does not turn back by {last[0]:g} m')
        if not turns and (m.backing_out or m.phase != phase or m.index != index):
            wrong.append(f'at {100 * reading:.1f}% it does not go on')
    return wrong


@pytest.mark.parametrize('kind,seconds,line', _SNAPSHOTS)
def test_the_budget_is_what_it_comes_to_by_hand(kind, seconds, line):
    """Both the cost and the decision, 0.1% either side of the line."""
    assert _budget_wrong(kind, seconds, line) == []


@pytest.mark.parametrize('wait', [120.0, 0.0])
def test_the_budget_check_finds_a_wait_counted_twice_or_not_at_all(wait, monkeypatch):
    """The negative control: with the pilot's wait wrong, cost and decision both fail."""
    whole = Mission.battery_needed

    def counted(self, s):
        need, seconds = whole(self, s)
        extra = wait - self.config.handover_wait
        return need + extra * self.drain(s), seconds + extra
    monkeypatch.setattr(Mission, 'battery_needed', counted)
    for kind, seconds, line in _SNAPSHOTS[:2]:
        wrong = _budget_wrong(kind, seconds, line)
        assert sum(w.startswith('cost') for w in wrong) == 2, wrong
        side = 'does not go on' if wait > 60.0 else 'does not turn back'
        assert any(side in w for w in wrong), wrong
