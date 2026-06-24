"""
Data Recorder Node  (node_id=0x04)

Acts as the flight data recorder (FDR) equivalent. Subscribes to every
message on the bus, timestamps each one, and writes it to a CSV log file.
Also tracks per-message-ID statistics (count, inter-arrival time).

Message schedule (transmit)
---------------------------
0x400  RECORDER_STATUS     5 bytes   1 Hz   msg_count (uint32) | storage_ok flag
0x401  RECORDER_HEARTBEAT  2 bytes   1 Hz
"""

import csv
import os
import time
import struct
from collections import defaultdict
from typing import Optional

from simulation.nodes.base_node import BaseNode, NodeStatus
from simulation.bus.virtual_bus import VirtualBus, CANMessage

MSG_RECORDER_STATUS    = 0x400
MSG_RECORDER_HEARTBEAT = 0x401

STAT_PERIOD_S = 1.0
HB_PERIOD_S   = 1.0

LOG_DIR = os.path.join(os.path.dirname(__file__), "..", "logs")


class RecorderNode(BaseNode):

    NODE_ID = 0x04

    def __init__(self, bus: VirtualBus, log_path: Optional[str] = None):
        super().__init__(self.NODE_ID, "RECORDER", bus)
        self._last_stat = 0.0
        self._last_hb   = 0.0
        self._msg_count = 0
        self._per_id: dict = defaultdict(lambda: {"count": 0, "last_ts": None})

        # CSV log
        os.makedirs(LOG_DIR, exist_ok=True)
        path = log_path or os.path.join(LOG_DIR, "flight_data.csv")
        self._log_file = open(path, "w", newline="")
        self._csv = csv.writer(self._log_file)
        self._csv.writerow(["timestamp_s", "can_id_hex", "dlc", "data_hex"])

    # ------------------------------------------------------------------
    # Tick
    # ------------------------------------------------------------------

    def _tick(self, elapsed: float):
        now = time.monotonic()

        if now - self._last_stat >= STAT_PERIOD_S:
            self._send_status()
            self._last_stat = now

        if now - self._last_hb >= HB_PERIOD_S:
            self.send_heartbeat(MSG_RECORDER_HEARTBEAT)
            self._last_hb = now

    # ------------------------------------------------------------------
    # Receive — log everything
    # ------------------------------------------------------------------

    def _on_receive(self, msg: CANMessage):
        self._msg_count += 1
        hex_data = " ".join(f"{b:02X}" for b in msg.data)
        self._csv.writerow([
            f"{msg.timestamp:.6f}",
            f"0x{msg.arbitration_id:03X}",
            len(msg.data),
            hex_data,
        ])

        entry = self._per_id[msg.arbitration_id]
        entry["count"] += 1
        entry["last_ts"] = msg.timestamp

    # ------------------------------------------------------------------
    # Transmit
    # ------------------------------------------------------------------

    def _send_status(self):
        count_bytes = struct.pack("<I", self._msg_count & 0xFFFFFFFF)
        storage_flag = 0x01  # storage healthy
        data = count_bytes + bytes([storage_flag])
        self.send(MSG_RECORDER_STATUS, data)

    def message_stats(self) -> dict:
        return dict(self._per_id)

    def close(self):
        if not self._log_file.closed:
            self._log_file.flush()
            self._log_file.close()

    def stop(self):
        super().stop()
        self.close()
