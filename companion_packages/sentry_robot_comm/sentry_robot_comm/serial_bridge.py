"""ROS 2 bridge between the Jetson and the sentry_ctrl STM32 (USB CDC, 0x5A frames)."""

from __future__ import annotations

import os
import select
import struct
import threading
import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sentry_robot_interfaces.msg import (
    GimbalJointState,
    RobotImu,
    RobotMotion,
    RobotStateInfo,
)

from . import protocol


class SerialPort:
    """Minimal raw-mode file descriptor wrapper with reopen support."""

    def __init__(self, path: str, baud: int, logger) -> None:
        self._path = path
        self._baud = baud
        self._logger = logger
        self._fd = -1
        self._lock = threading.Lock()

    def ensure_open(self) -> bool:
        if self._fd >= 0:
            return True
        try:
            fd = os.open(self._path, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        except OSError as exc:
            self._logger.error("cannot open %s: %s" % (self._path, exc))
            return False
        try:
            self._configure(fd)
        except Exception as exc:  # pragma: no cover - hardware dependent
            self._logger.warning("termios setup failed: %s" % exc)
        with self._lock:
            self._fd = fd
        self._logger.info("opened %s (baud %d, CDC ignores baud)" % (self._path, self._baud))
        return True

    def _configure(self, fd: int) -> None:
        import termios

        attrs = termios.tcgetattr(fd)
        iflag, oflag, cflag, lflag, _ispeed, _ospeed, cc = attrs
        iflag = 0
        oflag = 0
        lflag = 0
        cflag = (cflag & ~(termios.CSIZE | termios.PARENB | termios.CSTOPB)) | termios.CS8 | termios.CREAD | termios.CLOCAL
        cc = list(cc)
        cc[termios.VMIN] = 0
        cc[termios.VTIME] = 0
        termios.tcsetattr(fd, termios.TCSANOW, [iflag, oflag, cflag, lflag, termios.B115200, termios.B115200, cc])

    def close(self) -> None:
        with self._lock:
            if self._fd >= 0:
                try:
                    os.close(self._fd)
                finally:
                    self._fd = -1

    def read_some(self, timeout: float = 0.2) -> bytes:
        with self._lock:
            fd = self._fd
        if fd < 0:
            return b""
        try:
            ready, _, _ = select.select([fd], [], [], timeout)
        except (OSError, ValueError):
            self.close()
            return b""
        if not ready:
            return b""
        try:
            return os.read(fd, 4096)
        except BlockingIOError:
            return b""
        except OSError:
            self.close()
            return b""

    def write(self, data: bytes) -> bool:
        with self._lock:
            fd = self._fd
            if fd < 0:
                return False
            try:
                view = memoryview(data)
                sent = 0
                while sent < len(view):
                    sent += os.write(fd, view[sent:])
                return True
            except (BlockingIOError, OSError):
                return False


class SentrySerialBridge(Node):
    def __init__(self) -> None:
        super().__init__("sentry_serial_bridge")

        self.declare_parameter("port", "/dev/ttyACM0")
        self.declare_parameter("baud_rate", 115200)
        self.declare_parameter("cmd_rate_hz", 20.0)
        self.declare_parameter("cmd_vel_timeout_ms", 300)
        self.declare_parameter("gimbal_timeout_ms", 300)
        self.declare_parameter("use_gimbal", False)
        self.declare_parameter("status_log_period_s", 5.0)

        port = self.get_parameter("port").value
        baud = int(self.get_parameter("baud_rate").value)
        cmd_rate = float(self.get_parameter("cmd_rate_hz").value)
        self._cmd_vel_timeout = float(self.get_parameter("cmd_vel_timeout_ms").value) / 1000.0
        self._gimbal_timeout = float(self.get_parameter("gimbal_timeout_ms").value) / 1000.0
        self._use_gimbal = bool(self.get_parameter("use_gimbal").value)

        qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
        sensor_qos = QoSProfile(depth=50, reliability=ReliabilityPolicy.BEST_EFFORT)

        self._pub_imu = self.create_publisher(RobotImu, "/serial/imu", sensor_qos)
        self._pub_info = self.create_publisher(RobotStateInfo, "/serial/robot_state_info", qos)
        self._pub_motion = self.create_publisher(RobotMotion, "/serial/robot_motion", sensor_qos)
        self._pub_joint = self.create_publisher(GimbalJointState, "/serial/gimbal_joint_state", sensor_qos)

        self.create_subscription(Twist, "/cmd_vel", self._on_cmd_vel, qos)
        if self._use_gimbal:
            from geometry_msgs.msg import Vector3

            self.create_subscription(Vector3, "/serial/gimbal_target", self._on_gimbal_target, qos)

        self._serial = SerialPort(port, baud, self.get_logger())
        self._parser = protocol.Parser()

        self._last_cmd_vel = None  # type: Optional[Tuple[float, float, float]]
        self._last_cmd_vel_time = 0.0
        self._last_gimbal = None  # type: Optional[Tuple[float, float]]
        self._last_gimbal_time = 0.0

        self._rx_count = {pid: 0 for pid in protocol.PACKET_SIZE}
        self._tx_count = 0
        self._tx_fail = 0

        self._reader = threading.Thread(target=self._read_loop, name="serial-reader", daemon=True)
        self._reader.start()

        self.create_timer(1.0 / max(cmd_rate, 1.0), self._send_command)
        self.create_timer(float(self.get_parameter("status_log_period_s").value), self._log_status)
        self.get_logger().info("sentry_serial_bridge ready (port=%s, %.1f Hz cmd)" % (port, cmd_rate))

    # ------------------------------------------------------------------ input
    def _on_cmd_vel(self, msg: Twist) -> None:
        self._last_cmd_vel = (msg.linear.x, msg.linear.y, msg.angular.z)
        self._last_cmd_vel_time = time.monotonic()

    def _on_gimbal_target(self, msg) -> None:
        self._last_gimbal = (msg.x, msg.y)
        self._last_gimbal_time = time.monotonic()

    # --------------------------------------------------------------- channels
    def _read_loop(self) -> None:
        while rclpy.ok():
            if not self._serial.ensure_open():
                time.sleep(0.5)
                continue
            data = self._serial.read_some(0.2)
            if not data:
                continue
            for frame in self._parser.feed(data):
                self._handle_frame(frame)

    def _handle_frame(self, frame: protocol.Frame) -> None:
        pid = frame.packet_id
        if pid not in protocol.PACKET_SIZE:
            return
        if len(frame.raw) != protocol.PACKET_SIZE[pid]:
            return
        self._rx_count[pid] += 1
        if pid == protocol.IMU_ID:
            stamp, values = protocol.decode_imu(frame.raw)
            msg = RobotImu()
            msg.timestamp_ms = stamp
            msg.yaw, msg.pitch, msg.roll, msg.yaw_vel, msg.pitch_vel, msg.roll_vel = values
            self._pub_imu.publish(msg)
        elif pid == protocol.INFO_ID:
            stamp, robot_type, state = protocol.decode_info(frame.raw)
            msg = RobotStateInfo()
            msg.timestamp_ms = stamp
            msg.type = robot_type
            msg.state = state
            self._pub_info.publish(msg)
        elif pid == protocol.MOTION_ID:
            stamp, values = protocol.decode_motion(frame.raw)
            msg = RobotMotion()
            msg.timestamp_ms = stamp
            msg.vx, msg.vy, msg.wz = values
            self._pub_motion.publish(msg)
        elif pid == protocol.JOINT_ID:
            stamp, values = protocol.decode_joint(frame.raw)
            msg = GimbalJointState()
            msg.timestamp_ms = stamp
            msg.pitch, msg.yaw = values
            self._pub_joint.publish(msg)

    # ----------------------------------------------------------------- output
    def _send_command(self) -> None:
        if not self._serial.ensure_open():
            return
        now = time.monotonic()
        active = (
            self._last_cmd_vel is not None
            and (now - self._last_cmd_vel_time) <= self._cmd_vel_timeout
        )
        if active:
            vx, vy, wz = self._last_cmd_vel
            timestamp = int(time.time() * 1000.0) & 0xFFFFFFFF
            if timestamp == 0:
                timestamp = 1
            vx = protocol.clamp(vx, 5.0)
            vy = protocol.clamp(vy, 5.0)
            wz = protocol.clamp(wz, 20.0)
        else:
            vx = vy = wz = 0.0
            timestamp = 0  # heartbeat only: firmware will not take control

        gimbal_pitch = protocol.NAN
        gimbal_yaw = protocol.NAN
        if (
            self._use_gimbal
            and self._last_gimbal is not None
            and (now - self._last_gimbal_time) <= self._gimbal_timeout
        ):
            gimbal_pitch = protocol.clamp(self._last_gimbal[0], 3.1415927)
            gimbal_yaw = protocol.clamp(self._last_gimbal[1], 3.1415927)

        payload = protocol.build_cmd_payload(vx, vy, wz, gimbal_pitch, gimbal_yaw)
        frame = protocol.build_frame(protocol.CMD_ID, timestamp, payload)
        if self._serial.write(frame):
            self._tx_count += 1
        else:
            self._tx_fail += 1

    # ---------------------------------------------------------------- status
    def _log_status(self) -> None:
        total_rx = sum(self._rx_count.values())
        counts = " ".join(
            "%s=%d" % (protocol.NAME[pid], n) for pid, n in sorted(self._rx_count.items())
        )
        self.get_logger().info(
            "rx=%d [%s] crc8_err=%d crc16_err=%d len_err=%d tx=%d tx_fail=%d"
            % (
                total_rx,
                counts,
                self._parser.crc8_errors,
                self._parser.crc16_errors,
                self._parser.length_errors,
                self._tx_count,
                self._tx_fail,
            )
        )

    def destroy_node(self) -> bool:
        try:
            self._serial.close()
        finally:
            return super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = SentrySerialBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
