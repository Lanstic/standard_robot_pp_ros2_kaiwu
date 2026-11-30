"""STM32 (sentry_ctrl) <-> Jetson USB CDC protocol, 0x5A frame family.

Frame (all little endian)::

    0x5A | len | id | CRC8 | timestamp (uint32, ms) | data (len - 4 bytes) | CRC16

* ``len``      = 4 + len(data);  total = 4 + len + 2
* ``CRC8``     over ``sof/len/id``          (init 0xFF, table from firmware)
* ``CRC16``    over ``sof .. data``         (init 0xFFFF, table from firmware)
* CRCs are stored little endian.

Payload sizes (firmware static asserts)::

    cmd 0x01 -> data 39 B, len 43, total 49
    imu 0x02 -> data 24 B, len 28, total 34
    info 0x03 -> data  3 B, len  7, total 13
    motion 0x08 -> data 12 B, len 16, total 22
    joint 0x0C -> data  8 B, len 12, total 18
"""

from __future__ import annotations

import math
import struct
from typing import List, NamedTuple, Optional, Tuple

from .crc_tables import CRC16_TAB, CRC8_TAB

SOF = 0x5A
MAX_LEN = 80

CMD_ID = 0x01
IMU_ID = 0x02
INFO_ID = 0x03
MOTION_ID = 0x08
JOINT_ID = 0x0C

PACKET_SIZE = {
    CMD_ID: 49,
    IMU_ID: 34,
    INFO_ID: 13,
    MOTION_ID: 22,
    JOINT_ID: 18,
}

NAME = {
    CMD_ID: "cmd",
    IMU_ID: "imu",
    INFO_ID: "info",
    MOTION_ID: "motion",
    JOINT_ID: "joint",
}

NAN = float("nan")


def crc8(data: bytes, init: int = 0xFF) -> int:
    """CRC8 as in sentry_ctrl get_CRC8_check_sum()."""
    value = init
    for byte in data:
        value = CRC8_TAB[value ^ byte]
    return value


def crc16(data: bytes, init: int = 0xFFFF) -> int:
    """CRC16 as in sentry_ctrl get_CRC16_check_sum()."""
    value = init
    for byte in data:
        value = ((value >> 8) ^ CRC16_TAB[(value ^ byte) & 0xFF]) & 0xFFFF
    return value


def build_frame(packet_id: int, timestamp_ms: int, payload: bytes) -> bytes:
    """Build a full frame the STM32 parser accepts."""
    length = 4 + len(payload)
    if not 1 <= length <= MAX_LEN:
        raise ValueError("payload too long for len field: %d" % length)
    head = bytes((SOF, length, packet_id, 0))
    crc8_value = crc8(head[:3])
    body = bytes((SOF, length, packet_id, crc8_value))
    body += struct.pack("<I", timestamp_ms & 0xFFFFFFFF)
    body += payload
    return body + struct.pack("<H", crc16(body))


def build_cmd_payload(
    vx: float,
    vy: float,
    wz: float,
    gimbal_pitch: float = NAN,
    gimbal_yaw: float = NAN,
    fire: int = 0,
    fric_on: int = 0,
    tracking: int = 0,
) -> bytes:
    """39-byte payload of packet 0x01.

    Gimbal angles are NaN by default: the firmware only takes gimbal control
    when both angles pass its ``value == value`` (non-NaN) validity check, so
    NaN keeps the gimbal on RC control.
    """
    return struct.pack(
        "<3f4f2f3B",
        vx,
        vy,
        wz,
        0.0,
        0.0,
        0.0,
        0.0,
        gimbal_pitch,
        gimbal_yaw,
        fire & 0xFF,
        fric_on & 0xFF,
        tracking & 0xFF,
    )


def decode_imu(frame: bytes) -> Tuple[int, Tuple[float, ...]]:
    timestamp_ms = struct.unpack_from("<I", frame, 4)[0]
    return timestamp_ms, struct.unpack_from("<6f", frame, 8)


def decode_info(frame: bytes) -> Tuple[int, int, int]:
    timestamp_ms = struct.unpack_from("<I", frame, 4)[0]
    robot_type, state = struct.unpack_from("<HB", frame, 8)
    return timestamp_ms, robot_type, state


def decode_motion(frame: bytes) -> Tuple[int, Tuple[float, float, float]]:
    timestamp_ms = struct.unpack_from("<I", frame, 4)[0]
    return timestamp_ms, struct.unpack_from("<3f", frame, 8)


def decode_joint(frame: bytes) -> Tuple[int, Tuple[float, float]]:
    timestamp_ms = struct.unpack_from("<I", frame, 4)[0]
    return timestamp_ms, struct.unpack_from("<2f", frame, 8)


class Frame(NamedTuple):
    packet_id: int
    raw: bytes


class Parser:
    """Incremental 0x5A frame parser with CRC validation."""

    def __init__(self) -> None:
        self._buf = bytearray()
        self.crc8_errors = 0
        self.crc16_errors = 0
        self.length_errors = 0

    def feed(self, data: bytes) -> List[Frame]:
        self._buf += data
        frames: List[Frame] = []
        buf = self._buf
        while True:
            start = buf.find(SOF)
            if start < 0:
                buf.clear()
                break
            if start:
                del buf[:start]
            if len(buf) < 2:
                break
            length = buf[1]
            if length == 0 or length > MAX_LEN:
                self.length_errors += 1
                del buf[:1]
                continue
            total = 4 + length + 2
            if len(buf) < total:
                break
            frame = bytes(buf[:total])
            if crc8(frame[:3]) != frame[3]:
                self.crc8_errors += 1
                del buf[:1]
                continue
            if crc16(frame[: total - 2]) != struct.unpack_from("<H", frame, total - 2)[0]:
                self.crc16_errors += 1
                del buf[:1]
                continue
            frames.append(Frame(frame[2], frame))
            del buf[:total]
        return frames


def clamp(value: float, limit: float) -> float:
    """Clamp while passing NaN through (firmware treats NaN as invalid)."""
    if math.isnan(value):
        return value
    return max(-limit, min(limit, value))


__all__ = [
    "SOF",
    "CMD_ID",
    "IMU_ID",
    "INFO_ID",
    "MOTION_ID",
    "JOINT_ID",
    "PACKET_SIZE",
    "NAME",
    "NAN",
    "crc8",
    "crc16",
    "build_frame",
    "build_cmd_payload",
    "decode_imu",
    "decode_info",
    "decode_motion",
    "decode_joint",
    "Parser",
    "Frame",
    "clamp",
]
