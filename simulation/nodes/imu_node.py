import math
import struct
import time
import random

from simulation.nodes.base_node import BaseNode, NodeStatus
from simulation.bus.virtual_bus import VirtualBus

MSG_IMU_ACCEL     = 0x100
MSG_IMU_GYRO      = 0x101
MSG_IMU_HEARTBEAT = 0x102

ACCEL_PERIOD_S = 1.0 / 100
GYRO_PERIOD_S  = 1.0 / 100
HB_PERIOD_S    = 1.0

ACCEL_SCALE = 0.001   # 1 LSB = 0.001 m/s²
GYRO_SCALE  = 0.01    # 1 LSB = 0.01 deg/s


def _encode_int16(value: float, scale: float) -> int:
    raw = int(round(value / scale))
    return max(-32767, min(32767, raw))


class IMUNode(BaseNode):

    NODE_ID = 0x01

    def __init__(self, bus: VirtualBus):
        super().__init__(self.NODE_ID, "IMU", bus)
        self._last_accel = 0.0
        self._last_gyro  = 0.0
        self._last_hb    = 0.0

    def _tick(self, elapsed: float):
        now = time.monotonic()

        if now - self._last_accel >= ACCEL_PERIOD_S:
            self._send_accel(elapsed)
            self._last_accel = now

        if now - self._last_gyro >= GYRO_PERIOD_S:
            self._send_gyro(elapsed)
            self._last_gyro = now

        if now - self._last_hb >= HB_PERIOD_S:
            self.send_heartbeat(MSG_IMU_HEARTBEAT)
            self._last_hb = now

    def _send_accel(self, t: float):
        ax = 0.15 * math.sin(2 * math.pi * 0.5 * t) + random.gauss(0, 0.002)
        ay = 0.10 * math.cos(2 * math.pi * 0.3 * t) + random.gauss(0, 0.002)
        az = 9.81 + 0.05 * math.sin(2 * math.pi * 0.1 * t) + random.gauss(0, 0.005)

        ts_ms = int(t * 1000) & 0xFFFF

        data = struct.pack(
            "<hhhH",
            _encode_int16(ax, ACCEL_SCALE),
            _encode_int16(ay, ACCEL_SCALE),
            _encode_int16(az, ACCEL_SCALE),
            ts_ms,
        )
        self.send(MSG_IMU_ACCEL, data)

    def _send_gyro(self, t: float):
        gx = 2.0 * math.sin(2 * math.pi * 0.2 * t) + random.gauss(0, 0.05)
        gy = 1.5 * math.cos(2 * math.pi * 0.15 * t) + random.gauss(0, 0.05)
        gz = 0.3 * math.sin(2 * math.pi * 0.05 * t) + random.gauss(0, 0.02)

        ts_ms = int(t * 1000) & 0xFFFF

        data = struct.pack(
            "<hhhH",
            _encode_int16(gx, GYRO_SCALE),
            _encode_int16(gy, GYRO_SCALE),
            _encode_int16(gz, GYRO_SCALE),
            ts_ms,
        )
        self.send(MSG_IMU_GYRO, data)
