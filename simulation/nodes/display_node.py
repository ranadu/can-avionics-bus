import struct
import time

from simulation.nodes.base_node import BaseNode, NodeStatus
from simulation.bus.virtual_bus import VirtualBus, CANMessage
from simulation.nodes.imu_node  import MSG_IMU_ACCEL, MSG_IMU_GYRO, ACCEL_SCALE, GYRO_SCALE
from simulation.nodes.gps_node  import MSG_GPS_POSITION

MSG_DISPLAY_STATUS    = 0x300
MSG_DISPLAY_HEARTBEAT = 0x301

STAT_PERIOD_S = 1.0
HB_PERIOD_S   = 1.0


class DisplayNode(BaseNode):

    NODE_ID = 0x03

    def __init__(self, bus: VirtualBus):
        super().__init__(self.NODE_ID, "DISPLAY", bus)
        self._last_stat = 0.0
        self._last_hb   = 0.0
        self._pages     = 0
        self._mode      = 0x01

        self.latest_accel = (0.0, 0.0, 0.0)
        self.latest_gyro  = (0.0, 0.0, 0.0)
        self.latest_lat   = 0.0
        self.latest_lon   = 0.0

    def _tick(self, elapsed: float):
        now = time.monotonic()

        if now - self._last_stat >= STAT_PERIOD_S:
            self._send_status()
            self._last_stat = now

        if now - self._last_hb >= HB_PERIOD_S:
            self.send_heartbeat(MSG_DISPLAY_HEARTBEAT)
            self._last_hb = now

    def _on_receive(self, msg: CANMessage):
        if msg.arbitration_id == MSG_IMU_ACCEL and len(msg.data) >= 6:
            ax, ay, az = struct.unpack_from("<hhh", msg.data)
            self.latest_accel = (
                ax * ACCEL_SCALE,
                ay * ACCEL_SCALE,
                az * ACCEL_SCALE,
            )
            self._pages += 1

        elif msg.arbitration_id == MSG_IMU_GYRO and len(msg.data) >= 6:
            gx, gy, gz = struct.unpack_from("<hhh", msg.data)
            self.latest_gyro = (
                gx * GYRO_SCALE,
                gy * GYRO_SCALE,
                gz * GYRO_SCALE,
            )

        elif msg.arbitration_id == MSG_GPS_POSITION and len(msg.data) >= 8:
            lat_raw, lon_raw = struct.unpack_from("<ii", msg.data)
            self.latest_lat = lat_raw / 1e7
            self.latest_lon = lon_raw / 1e7

    def _send_status(self):
        pages_lo = self._pages & 0xFF
        pages_hi = (self._pages >> 8) & 0xFF
        data = bytes([self._mode, pages_lo, pages_hi])
        self.send(MSG_DISPLAY_STATUS, data)
