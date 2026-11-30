"""Keyboard teleop for the sentry chassis (mecanum: WASD + QE yaw)."""

from __future__ import annotations

import atexit
import os
import select
import sys
import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node

try:
    import termios
    import tty
except ImportError:  # pragma: no cover - non-POSIX
    termios = None
    tty = None

# key -> (axis, sign) ; axis: 0 = vx, 1 = vy, 2 = wz
KEY_AXIS = {
    "w": (0, 1.0),
    "s": (0, -1.0),
    "a": (1, 1.0),
    "d": (1, -1.0),
    "q": (2, 1.0),
    "e": (2, -1.0),
}
QUIT_KEYS = {"\x03", "\x1b"}  # Ctrl-C, ESC

HELP = """
sentry 键盘遥控 (mecanum)
  w / s : 前进 / 后退      a / d : 左移 / 右移
  q / e : 左旋 / 右旋      space : 立即停止
  Ctrl-C 或 ESC : 退出
按住按键持续运动；松开约 {hold:.1f}s 后自动归零。
"""


class KeyboardTeleop(Node):
    def __init__(self) -> None:
        super().__init__("keyboard_teleop")
        self.declare_parameter("linear_speed", 0.3)
        self.declare_parameter("lateral_speed", 0.3)
        self.declare_parameter("yaw_speed", 0.8)
        self.declare_parameter("publish_rate", 20.0)
        self.declare_parameter("hold_timeout", 0.3)
        self.declare_parameter("script", "")

        self._vx_limit = float(self.get_parameter("linear_speed").value)
        self._vy_limit = float(self.get_parameter("lateral_speed").value)
        self._wz_limit = float(self.get_parameter("yaw_speed").value)
        self._rate = max(float(self.get_parameter("publish_rate").value), 1.0)
        self._hold = float(self.get_parameter("hold_timeout").value)
        self._script = str(self.get_parameter("script").value)

        self._pub = self.create_publisher(Twist, "/cmd_vel", 10)
        self._stamp = [0.0, 0.0, 0.0]  # last key time per axis
        self._value = [0.0, 0.0, 0.0]  # current command per axis
        self._limit = (self._vx_limit, self._vy_limit, self._wz_limit)
        self._running = True

    # ------------------------------------------------------------------ state
    def apply_key(self, key: str, quiet: bool = False) -> None:
        if key == " " or key == "x":
            self._value = [0.0, 0.0, 0.0]
            self._stamp = [0.0, 0.0, 0.0]
            if not quiet:
                self.get_logger().info("stop")
            return
        if key not in KEY_AXIS:
            return
        axis, sign = KEY_AXIS[key]
        self._value[axis] = sign * self._limit[axis]
        self._stamp[axis] = time.monotonic()
        if not quiet:
            self.get_logger().info("cmd vx=%.2f vy=%.2f wz=%.2f" % tuple(self._value))

    def _decay(self) -> None:
        now = time.monotonic()
        for axis in range(3):
            if self._stamp[axis] and (now - self._stamp[axis]) > self._hold:
                if self._value[axis] != 0.0:
                    self.get_logger().info("timeout -> axis %d zeroed" % axis)
                self._value[axis] = 0.0
                self._stamp[axis] = 0.0

    def publish(self) -> None:
        self._decay()
        msg = Twist()
        msg.linear.x = self._value[0]
        msg.linear.y = self._value[1]
        msg.angular.z = self._value[2]
        self._pub.publish(msg)

    # ------------------------------------------------------------------ modes
    def run_script(self) -> None:
        """script format: "w:1.0;wa:1.0;space:0.5;q:1.0" (keys:seconds)."""
        steps = []
        for chunk in self._script.split(";"):
            chunk = chunk.strip()
            if not chunk:
                continue
            keys, _, duration = chunk.partition(":")
            steps.append((keys.replace("space", " "), float(duration or 0.5)))
        self.get_logger().info("script mode: %s" % steps)
        period = 1.0 / self._rate
        for keys, duration in steps:
            for ch in keys:
                self.apply_key(ch)
            end = time.monotonic() + duration
            while time.monotonic() < end:
                # refresh the hold timers so the whole step stays active
                for ch in keys:
                    self.apply_key(ch, quiet=True)
                self.publish()
                time.sleep(period)
        self._value = [0.0, 0.0, 0.0]
        self.publish()
        self.get_logger().info("script finished")

    def run_tty(self) -> None:
        fd = sys.stdin.fileno()
        old = termios.tcgetattr(fd)
        tty.setraw(fd)
        atexit.register(lambda: termios.tcsetattr(fd, termios.TCSADRAIN, old))
        period = 1.0 / self._rate
        try:
            sys.stdout.write(HELP.format(hold=self._hold))
            sys.stdout.flush()
            while self._running and rclpy.ok():
                ready, _, _ = select.select([sys.stdin], [], [], period)
                if ready:
                    data = os.read(fd, 64).decode("utf-8", "ignore")
                    for ch in data:
                        if ch in QUIT_KEYS:
                            self._running = False
                            break
                        self.apply_key(ch)
                self.publish()
        finally:
            termios.tcsetattr(fd, termios.TCSADRAIN, old)
            self.publish()

    def run(self) -> None:
        if self._script:
            self.run_script()
        else:
            self.run_tty()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = KeyboardTeleop()
    try:
        node.run()
    except KeyboardInterrupt:
        pass
    finally:
        node.publish()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
