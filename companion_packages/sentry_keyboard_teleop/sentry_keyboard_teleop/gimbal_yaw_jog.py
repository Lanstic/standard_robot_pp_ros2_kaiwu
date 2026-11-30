"""Jog one gimbal axis while holding the other, publishing to `cmd_gimbal_joint`.

Command frame depends on the firmware build:

  * `frame:=relative` (default, matches the ENCONDE build): `gimbal_cmd.yaw/pitch`
    are **encoder-relative** angles, i.e. exactly what `/serial/gimbal_joint_state`
    reports and what the RC path works in.  The firmware clamps pitch with
    `gimbal_relative_angle_limit()` against the flash-calibrated window.
  * `frame:=absolute` (older GYRO build): `gimbal_cmd.yaw/pitch` are IMU
    (INS) angles, i.e. `/serial/imu`.

Targets are published at 20 Hz; the driver drops gimbal control after
`gimbal_cmd_timeout_ms` (300 ms) and the firmware falls back to the RC.
"""

import math
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Imu, JointState

YAW_NAME = "gimbal_yaw_joint"
PITCH_NAME = "gimbal_pitch_joint"


def yaw_of(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def pitch_of(q) -> float:
    return math.asin(max(-1.0, min(1.0, 2.0 * (q.w * q.y - q.z * q.x))))


class GimbalJog(Node):
    def __init__(self) -> None:
        super().__init__("gimbal_jog")
        self.declare_parameter("axis", "yaw")            # "yaw" or "pitch"
        self.declare_parameter("frame", "relative")      # "relative" or "absolute"
        self.declare_parameter("delta", 0.15)            # rad, 0.15 ~ 8.6 deg
        self.declare_parameter("duration", 2.0)          # ramp time each way
        self.declare_parameter("hold", 0.8)              # hold at the far end
        self.declare_parameter("rate", 20.0)
        self.declare_parameter("return_to_start", True)

        self._axis = str(self.get_parameter("axis").value).lower()
        if self._axis not in ("yaw", "pitch"):
            raise ValueError("axis must be 'yaw' or 'pitch'")
        self._frame = str(self.get_parameter("frame").value).lower()
        if self._frame not in ("relative", "absolute"):
            raise ValueError("frame must be 'relative' or 'absolute'")
        self._delta = float(self.get_parameter("delta").value)
        self._duration = max(float(self.get_parameter("duration").value), 0.2)
        self._hold = max(float(self.get_parameter("hold").value), 0.0)
        self._rate = max(float(self.get_parameter("rate").value), 5.0)
        self._return = bool(self.get_parameter("return_to_start").value)

        best_effort = QoSProfile(depth=50, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(Imu, "/serial/imu", self._on_imu, best_effort)
        self.create_subscription(
            JointState, "/serial/gimbal_joint_state", self._on_joint, 20
        )
        self._pub = self.create_publisher(JointState, "cmd_gimbal_joint", 10)

        self._imu_yaw = None
        self._imu_pitch = None
        self._joint = {}
        self._start = None          # (yaw0, pitch0) in the active frame
        self._t0 = None
        self._done = False
        self.create_timer(1.0 / self._rate, self._tick)

    # ---------------------------------------------------------------- inputs
    def _on_imu(self, msg: Imu) -> None:
        self._imu_yaw = yaw_of(msg.orientation)
        self._imu_pitch = pitch_of(msg.orientation)
        self._maybe_start()

    def _on_joint(self, msg: JointState) -> None:
        for name, pos in zip(msg.name, msg.position):
            self._joint[name] = pos
        self._maybe_start()

    def _pose(self):
        """Current (yaw, pitch) in the configured command frame."""
        if self._frame == "absolute":
            if self._imu_yaw is None:
                return None
            return (self._imu_yaw, self._imu_pitch)
        if YAW_NAME not in self._joint or PITCH_NAME not in self._joint:
            return None
        return (self._joint[YAW_NAME], self._joint[PITCH_NAME])

    def _maybe_start(self) -> None:
        if self._start is not None:
            return
        pose = self._pose()
        if pose is None:
            return
        self._start = pose
        self._t0 = time.monotonic()
        self.get_logger().info(
            "start(%s): yaw=%.3f pitch=%.3f, axis=%s jog=%+.3f rad (%+.1f deg)"
            % (
                self._frame,
                pose[0],
                pose[1],
                self._axis,
                self._delta,
                math.degrees(self._delta),
            )
        )

    # ----------------------------------------------------------------- output
    def _tick(self) -> None:
        if self._start is None:
            return
        pose = self._pose()
        if pose is None:
            return
        t = time.monotonic() - self._t0
        d = self._duration
        h = self._hold
        if t < d:
            frac = t / d
        elif t < d + h:
            frac = 1.0
        elif self._return and t < 2.0 * d + h:
            frac = 1.0 - (t - d - h) / d
        else:
            if not self._done:
                self._done = True
                self.get_logger().info("done: %s jog finished" % self._axis)
            return

        yaw_cmd, pitch_cmd = pose
        if self._axis == "yaw":
            yaw_cmd = math.atan2(
                math.sin(self._start[0] + self._delta * frac),
                math.cos(self._start[0] + self._delta * frac),
            )
        else:
            pitch_cmd = self._start[1] + self._delta * frac

        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = [YAW_NAME, PITCH_NAME]
        msg.position = [yaw_cmd, pitch_cmd]
        self._pub.publish(msg)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = GimbalJog()
    try:
        while rclpy.ok() and not node._done:
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
