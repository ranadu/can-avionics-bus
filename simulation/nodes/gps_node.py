import math
import struct
import time
import random

from simulation.nodes.base_node import BaseNode, NodeStatus
from simulation.bus.virtual_bus import VirtualBus

MSG_GPS_POSITION  = 0x200
MSG_GPS_VELOCITY  = 0x201
MSG_GPS_STATUS    = 0x202
MSG_GPS_HEARTBEAT = 0x203

POS_PERIOD_S  = 1.0 / 10
HB_PERIOD_S   = 1.0
STAT_PERIOD_S = 1.0

ORIGIN_LAT_DEG =  23.4162
ORIGIN_LON_DEG =  25.6628
ORIGIN_ALT_M   = 3500.0

GROUND_SPEED_MS = 250.0   # ~900 km/h heading north
CLIMB_RATE_MS   = 0.5


class GPSNode(BaseNode):

    NODE_ID = 0x02

    def __init__(self, bus: VirtualBus):
        super().__init__(self.NODE_ID, "GPS", bus)
        self._last_pos  = 0.0
        self._last_hb   = 0.0
        self._last_stat = 0.0
        self._fix_type  = 3   # 3D fix
        self._num_sv    = 12

    def _tick(self, elapsed: float):
        now = time.monotonic()

        if now - self._last_pos >= POS_PERIOD_S:
            self._send_position(elapsed)
            self._send_velocity()
            self._last_pos = now

        if now - self._last_stat >= STAT_PERIOD_S:
            self._send_status()
            self._last_stat = now

        if now - self._last_hb >= HB_PERIOD_S:
            self.send_heartbeat(MSG_GPS_HEARTBEAT)
            self._last_hb = now

    def _send_position(self, t: float):
        # 1 degree latitude ≈ 111 139 m
        delta_lat = (GROUND_SPEED_MS * t) / 111_139.0
        lat = ORIGIN_LAT_DEG + delta_lat + random.gauss(0, 1e-6)
        lon = ORIGIN_LON_DEG + random.gauss(0, 1e-6)
        alt_mm = int((ORIGIN_ALT_M + CLIMB_RATE_MS * t) * 1000)

        lat_raw = int(lat * 1e7)
        lon_raw = int(lon * 1e7)

        data = struct.pack("<ii", lat_raw, lon_raw)
        self.send(MSG_GPS_POSITION, data)

        # Altitude as separate 4-byte message
        self.send(MSG_GPS_VELOCITY, struct.pack("<i", alt_mm)[:4] + b'\x00\x02')

    def _send_velocity(self):
        vn = int(GROUND_SPEED_MS * 100 + random.gauss(0, 5))
        ve = int(random.gauss(0, 20))   # crosswind
        vd = int(-CLIMB_RATE_MS * 100 + random.gauss(0, 3))

        vn = max(-32768, min(32767, vn))
        ve = max(-32768, min(32767, ve))
        vd = max(-32768, min(32767, vd))

        data = struct.pack("<hhh", vn, ve, vd)
        self.send(MSG_GPS_VELOCITY, data)

    def _send_status(self):
        hdop = max(0, min(255, int(random.gauss(8, 0.5))))   # ~0.8 HDOP
        data = bytes([self._fix_type, self._num_sv, hdop, 0x00])
        self.send(MSG_GPS_STATUS, data)
