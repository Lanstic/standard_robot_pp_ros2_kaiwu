"""Rotate Livox IMU samples from the raw LiDAR frame into the robot base frame.

Why this exists
---------------
The Livox MID-360S driver applies `extrinsic_parameter` to the **point cloud**
only, so points arrive in the robot base frame while `/livox/imu` is still in the
raw (tilted) LiDAR frame. Feeding both to point_lio makes it initialise as if the
IMU z axis were up, which corrupts the attitude estimate (observed ~60 deg tilt).

This node rotates accel/gyro by the mount rotation so both streams live in the
same frame, which is point_lio's assumption.

Parameters: roll/pitch/yaw in radians, defaults match the sentry mount
(pitch 60 deg = 1.0472, yaw 90 deg = 1.5708).
"""

import math

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu


def rot_matrix(roll: float, pitch: float, yaw: float):
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    return (
        (cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr),
        (sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr),
        (-sp, cp * sr, cp * cr),
    )


def apply(rot, v):
    return (
        rot[0][0] * v[0] + rot[0][1] * v[1] + rot[0][2] * v[2],
        rot[1][0] * v[0] + rot[1][1] * v[1] + rot[1][2] * v[2],
        rot[2][0] * v[0] + rot[2][1] * v[1] + rot[2][2] * v[2],
    )


class ImuFrameRotator(Node):
    def __init__(self) -> None:
        super().__init__("imu_frame_rotator")
        self.declare_parameter("roll", 0.0)
        self.declare_parameter("pitch", 1.0472)   # 60 deg
        self.declare_parameter("yaw", 1.5708)     # 90 deg
        self.declare_parameter("input_topic", "/livox/imu")
        self.declare_parameter("output_topic", "/livox/imu_rotated")

        self._rot = rot_matrix(
            float(self.get_parameter("roll").value),
            float(self.get_parameter("pitch").value),
            float(self.get_parameter("yaw").value),
        )
        in_topic = str(self.get_parameter("input_topic").value)
        out_topic = str(self.get_parameter("output_topic").value)
        self._pub = self.create_publisher(Imu, out_topic, 20)
        self.create_subscription(Imu, in_topic, self._cb, 20)
        self.get_logger().info(
            "rotating %s -> %s by rpy=(%.3f, %.3f, %.3f)"
            % (
                in_topic,
                out_topic,
                float(self.get_parameter("roll").value),
                float(self.get_parameter("pitch").value),
                float(self.get_parameter("yaw").value),
            )
        )

    def _cb(self, msg: Imu) -> None:
        out = Imu()
        out.header = msg.header
        a = msg.linear_acceleration
        out.linear_acceleration.x, out.linear_acceleration.y, out.linear_acceleration.z = apply(
            self._rot, (a.x, a.y, a.z)
        )
        g = msg.angular_velocity
        out.angular_velocity.x, out.angular_velocity.y, out.angular_velocity.z = apply(
            self._rot, (g.x, g.y, g.z)
        )
        out.orientation = msg.orientation
        out.orientation_covariance = msg.orientation_covariance
        out.angular_velocity_covariance = msg.angular_velocity_covariance
        out.linear_acceleration_covariance = msg.linear_acceleration_covariance
        self._pub.publish(out)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = ImuFrameRotator()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
