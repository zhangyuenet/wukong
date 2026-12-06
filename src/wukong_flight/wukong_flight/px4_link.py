# Copyright 2026 Yue Zhang
# SPDX-License-Identifier: Apache-2.0
"""
Thin ROS 2 wrapper around the PX4 uXRCE-DDS topics.

Everything that knows PX4 topic names, QoS and message fields lives here, so the
rest of Wukong talks in terms of VehicleState / Setpoint / Command.
所有与 PX4 话题名、QoS、消息字段有关的细节都集中在这里。
"""

import math
from typing import Union

from px4_msgs.msg import (GimbalDeviceAttitudeStatus, OffboardControlMode, TimesyncStatus,
                          TrajectorySetpoint, VehicleAttitude, VehicleCommand,
                          VehicleLandDetected, VehicleLocalPosition, VehicleStatus)
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy

from .mission import Command, Setpoint, VehicleState
from .pose_history import euler_from_quaternion, FrameShift, Pose6, PoseHistory

# QoS that matches the PX4 uXRCE-DDS bridge.
PX4_QOS = QoSProfile(
    reliability=ReliabilityPolicy.BEST_EFFORT,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
    history=HistoryPolicy.KEEP_LAST,
    depth=1,
)

# PX4 sends position at ~100 Hz and status at >= 1 Hz; older than this means lost.
POSITION_STALE_S = 0.5
STATUS_STALE_S = 2.0
# The gimbal reports its attitude at ~5 Hz (PX4's gz_bridge, MNT_MODE_OUT 2).
GIMBAL_STALE_S = 1.0


def px4_topic(direction: str, name: str, msg_type: type) -> str:
    """
    Return e.g. /fmu/out/vehicle_status_v1.

    PX4 >= 1.16 appends _v<N> to topics whose message has MESSAGE_VERSION > 0.
    PX4 1.16 起，MESSAGE_VERSION 大于 0 的消息，话题名会带 _v<N> 后缀。
    """
    version = getattr(msg_type, 'MESSAGE_VERSION', 0)
    suffix = f'_v{version}' if version else ''
    return f'/fmu/{direction}/{name}{suffix}'


class Px4Link:
    """Subscribes to vehicle state and publishes offboard setpoints and commands."""

    def __init__(self, node: Node) -> None:
        self._node = node
        self._status: VehicleStatus | None = None
        self._position: VehicleLocalPosition | None = None
        self._landed = True
        self._roll = 0.0
        self._pitch = 0.0
        self._status_t = -1.0
        self._position_t = -1.0
        self._gimbal: tuple = (math.nan, math.nan)     # (pitch, roll), radians
        self._gimbal_t = -1.0
        # Whether PX4 has ever reported a gimbal: the vehicle has one. Not whether
        # the last report is fresh: heavy perception in a worker thread once held
        # the reports back for over a second, and the photos were planned from the
        # side. PX4 报告过云台就说明有云台；不看最近的报告是否新鲜：后台线程的大量感知
        # 计算曾让报告延迟超过一秒，拍照被规划成了从侧面拍。
        self.gimbal_seen = False
        # Recent poses by time, for depth frames taken in flight. 最近的位姿，按时间，
        # 用于飞行中的深度帧。
        self.history = PoseHistory()
        # One continuous local frame across PX4's estimator resets: positions in
        # are taken less the resets, setpoints out sent plus them. 跨 PX4 估计器重置
        # 保持连续的本地坐标：收到的位置减去重置量，发出的设定点加上重置量。
        self.frame = FrameShift()

        node.create_subscription(
            VehicleStatus, px4_topic('out', 'vehicle_status', VehicleStatus),
            self._on_status, PX4_QOS)
        node.create_subscription(
            VehicleLocalPosition,
            px4_topic('out', 'vehicle_local_position', VehicleLocalPosition),
            self._on_position, PX4_QOS)
        node.create_subscription(
            VehicleLandDetected,
            px4_topic('out', 'vehicle_land_detected', VehicleLandDetected),
            self._on_land_detected, PX4_QOS)
        node.create_subscription(
            VehicleAttitude, px4_topic('out', 'vehicle_attitude', VehicleAttitude),
            self._on_attitude, PX4_QOS)
        node.create_subscription(
            TimesyncStatus, px4_topic('out', 'timesync_status', TimesyncStatus),
            self._on_timesync, PX4_QOS)
        node.create_subscription(
            GimbalDeviceAttitudeStatus,
            px4_topic('out', 'gimbal_device_attitude_status', GimbalDeviceAttitudeStatus),
            self._on_gimbal, PX4_QOS)

        self._mode_pub = node.create_publisher(
            OffboardControlMode,
            px4_topic('in', 'offboard_control_mode', OffboardControlMode), PX4_QOS)
        self._setpoint_pub = node.create_publisher(
            TrajectorySetpoint,
            px4_topic('in', 'trajectory_setpoint', TrajectorySetpoint), PX4_QOS)
        self._command_pub = node.create_publisher(
            VehicleCommand, px4_topic('in', 'vehicle_command', VehicleCommand), PX4_QOS)

    # -- input --------------------------------------------------------------

    def _now(self) -> float:
        return self._node.get_clock().now().nanoseconds * 1e-9

    def _now_us(self) -> int:
        return self._node.get_clock().now().nanoseconds // 1000

    def _on_status(self, msg: VehicleStatus) -> None:
        self._status, self._status_t = msg, self._now()

    def _on_position(self, msg: VehicleLocalPosition) -> None:
        self._position, self._position_t = msg, self._now()
        if self.frame.update(msg.xy_reset_counter, msg.delta_xy, msg.z_reset_counter,
                             msg.delta_z):
            dx, dy, dz = self.frame.shift
            missed = self.frame.missed
            self._node.get_logger().warning(
                f'PX4 reset its position estimate (now shifted {dx:+.2f} {dy:+.2f} {dz:+.2f} m '
                f'in all); following it' + (f'; {missed} missed' if missed else ''))
        if msg.xy_valid and msg.z_valid:
            x, y, z = self.frame.to_frame(msg.x, msg.y, msg.z)
            self.history.add_position(msg.timestamp_sample, x, y, z, reset=self.frame.resets)

    def _on_land_detected(self, msg: VehicleLandDetected) -> None:
        self._landed = bool(msg.landed)

    def _on_attitude(self, msg: VehicleAttitude) -> None:
        self._roll, self._pitch, _ = euler_from_quaternion(msg.q)   # Hamilton, FRD -> NED
        self.history.add_attitude(msg.timestamp_sample, msg.q, reset=msg.quat_reset_counter)

    def _on_gimbal(self, msg: GimbalDeviceAttitudeStatus) -> None:
        # The camera's attitude (FRD -> NED). Its yaw is not used: the gimbal
        # follows the body's heading, and the simulated gimbal's yaw reference
        # is not the vehicle's. 相机姿态；不用其偏航：云台跟随机体航向，仿真云台的偏航基准
        # 也与飞机不同。
        roll, pitch, _ = euler_from_quaternion(msg.q)
        self._gimbal, self._gimbal_t = (pitch, roll), self._now()
        self.gimbal_seen = True

    def _on_timesync(self, msg: TimesyncStatus) -> None:
        # Only the DDS link's own: a ground station's MAVLink time sync publishes
        # here too, with its own offset. 只用 DDS 链路自己的；地面站的 MAVLink 时间
        # 同步也发到这里，偏移不同。
        if msg.source_protocol == TimesyncStatus.SOURCE_PROTOCOL_DDS:
            self.history.set_offset(msg.estimated_offset, msg.timestamp)

    def pose_at(self, stamp_us: float, clock: str) -> Union[Pose6, str]:
        """
        Return the pose (local NED, heading, roll, pitch) at a frame's stamp on clock, or why not.

        In the continuous frame, like state(). See pose_history for the
        clocks. 和 state() 一样在连续坐标中。时钟见 pose_history。
        """
        p = self.history.pose_at(stamp_us, clock)
        return self.history.why_not if p is None else p

    def describe_ages(self) -> str:
        """How old the last status and position messages are, for the log."""
        t = self._now()

        def age(msg, stamp):
            return 'never' if msg is None else f'{t - stamp:.2f} s'
        pos = self._position
        valid = '' if pos is None else f', xy_valid={pos.xy_valid} z_valid={pos.z_valid}'
        return (f'status {age(self._status, self._status_t)}, '
                f'position {age(pos, self._position_t)} old{valid}')

    def state(self) -> VehicleState:
        t = self._now()
        st, pos = self._status, self._position
        connected = (st is not None and pos is not None
                     and t - self._status_t < STATUS_STALE_S
                     and t - self._position_t < POSITION_STALE_S)
        if not connected:
            return VehicleState(t=t, connected=False, position_valid=False)
        x, y, z = self.frame.to_frame(float(pos.x), float(pos.y), float(pos.z))
        return VehicleState(
            t=t,
            connected=True,
            position_valid=bool(pos.xy_valid and pos.z_valid),
            x=x, y=y, z=z,
            heading=float(pos.heading),
            speed=math.sqrt(pos.vx ** 2 + pos.vy ** 2 + pos.vz ** 2),
            armed=st.arming_state == VehicleStatus.ARMING_STATE_ARMED,
            offboard=st.nav_state == VehicleStatus.NAVIGATION_STATE_OFFBOARD,
            landing=st.nav_state == VehicleStatus.NAVIGATION_STATE_AUTO_LAND,
            landed=self._landed,
            preflight_ok=bool(st.pre_flight_checks_pass),
            roll=self._roll, pitch=self._pitch,
            resets_missed=self.frame.missed,
            gimbal_pitch=self._gimbal[0] if t - self._gimbal_t < GIMBAL_STALE_S else math.nan,
            gimbal_roll=self._gimbal[1] if t - self._gimbal_t < GIMBAL_STALE_S else math.nan,
        )

    # -- output -------------------------------------------------------------

    def send_setpoint(self, sp: Setpoint) -> None:
        """Position setpoint plus the offboard heartbeat. Must be sent at >= 2 Hz."""
        now = self._now_us()
        mode = OffboardControlMode()
        mode.position = True
        mode.timestamp = now
        self._mode_pub.publish(mode)

        msg = TrajectorySetpoint()
        msg.position = [float(v) for v in self.frame.to_px4(sp.x, sp.y, sp.z)]
        nan = float('nan')   # NaN = "not controlled" for PX4
        msg.velocity = [nan, nan, nan]
        msg.acceleration = [nan, nan, nan]
        msg.yaw = sp.yaw
        msg.yawspeed = nan
        msg.timestamp = now
        self._setpoint_pub.publish(msg)

    def send_command(self, command: Command) -> None:
        if command == Command.ENGAGE_OFFBOARD:
            # MAV_MODE_FLAG_CUSTOM_MODE_ENABLED=1, PX4 main mode OFFBOARD=6
            self._vehicle_command(VehicleCommand.VEHICLE_CMD_DO_SET_MODE, 1.0, 6.0)
        elif command == Command.ARM:
            self._vehicle_command(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, 1.0)
        elif command == Command.DISARM:
            self._vehicle_command(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, 0.0)
        elif command == Command.LAND:
            self._vehicle_command(VehicleCommand.VEHICLE_CMD_NAV_LAND)
        else:
            raise ValueError(command)

    def point_gimbal(self, pitch_deg: float) -> None:
        """
        Turn the gimbal camera to pitch_deg (negative down), facing the body's heading.

        Through PX4's gimbal manager (MAVLink gimbal protocol v2, MNT_MODE_IN 4):
        first take control of the gimbal, then ask for the attitude. Both are sent
        each time, so that a lost first message does no harm. 通过 PX4 的云台管理器：
        先取得云台控制权，再设定姿态；每次两条都发，丢掉第一条也不要紧。
        """
        # Control by whoever sends this (-2 = the sender itself), primary and secondary.
        self._vehicle_command(VehicleCommand.VEHICLE_CMD_DO_GIMBAL_MANAGER_CONFIGURE, -2.0, -2.0)
        nan = float('nan')
        # Pitch, yaw relative to the body (no lock flag), no rates, flags 0.
        self._vehicle_command(VehicleCommand.VEHICLE_CMD_DO_GIMBAL_MANAGER_PITCHYAW,
                              float(pitch_deg), 0.0, nan, nan, 0.0)

    def _vehicle_command(self, command: int, param1: float = 0.0, param2: float = 0.0,
                         param3: float = 0.0, param4: float = 0.0,
                         param5: float = 0.0) -> None:
        msg = VehicleCommand()
        msg.command = command
        msg.param1 = param1
        msg.param2 = param2
        msg.param3 = param3
        msg.param4 = param4
        msg.param5 = param5
        msg.target_system = 1
        msg.target_component = 1
        msg.source_system = 1
        msg.source_component = 1
        msg.from_external = True
        msg.timestamp = self._now_us()
        self._command_pub.publish(msg)
