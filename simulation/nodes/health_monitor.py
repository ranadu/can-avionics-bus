"""
Health Monitor Node  (node_id=0x05)

The highest-priority node on the network (lowest message IDs: 0x001, 0x010).
Watches for heartbeats from every other node and raises a FAULT_ALERT
(0x001) if a node misses more than MAX_MISSED_HB consecutive heartbeats.

A node is declared OFFLINE after OFFLINE_TIMEOUT_S of silence.

Message schedule (transmit)
---------------------------
0x001  FAULT_ALERT       4 bytes   on event   fault_code | node_id | data (uint16)
0x010  HEALTH_STATUS     6 bytes   1 Hz        one status byte per monitored node
0x011  MONITOR_HEARTBEAT 2 bytes   1 Hz
"""

import time
import struct
from dataclasses import dataclass, field
from typing import Dict, Optional
from colorama import Fore, Style, init as colorama_init

from simulation.nodes.base_node import BaseNode, NodeStatus
from simulation.bus.virtual_bus import VirtualBus, CANMessage

colorama_init(autoreset=True)

MSG_FAULT_ALERT       = 0x001
MSG_HEALTH_STATUS     = 0x010
MSG_MONITOR_HEARTBEAT = 0x011

# Heartbeat message IDs for each monitored node
HEARTBEAT_IDS = {
    "IMU":      0x102,
    "GPS":      0x203,
    "DISPLAY":  0x301,
    "RECORDER": 0x401,
}

NODE_IDS = {
    "IMU":      0x01,
    "GPS":      0x02,
    "DISPLAY":  0x03,
    "RECORDER": 0x04,
}

HB_TIMEOUT_S    = 2.5   # missed heartbeat threshold (node sends @ 1 Hz)
OFFLINE_TIMEOUT = 5.0   # declare offline after this many seconds silent
MAX_MISSED      = 2

HEALTH_PERIOD_S = 1.0
HB_PERIOD_S     = 1.0

# Fault codes
FC_NODE_TIMEOUT = 0x01
FC_NODE_OFFLINE = 0x02
FC_NODE_ERROR   = 0x03
FC_NODE_RECOVER = 0x10


@dataclass
class NodeHealth:
    name: str
    node_id: int
    status: NodeStatus = NodeStatus.OK
    last_hb_ts: float = field(default_factory=time.monotonic)
    missed_hbs: int = 0
    fault_active: bool = False


class HealthMonitor(BaseNode):

    NODE_ID = 0x05

    def __init__(self, bus: VirtualBus):
        super().__init__(self.NODE_ID, "HEALTH_MONITOR", bus)
        self._last_health = 0.0
        self._last_hb     = 0.0

        self._nodes: Dict[str, NodeHealth] = {
            name: NodeHealth(name=name, node_id=nid)
            for name, nid in NODE_IDS.items()
        }
        # Map heartbeat CAN ID → node name for fast lookup
        self._hb_map: Dict[int, str] = {
            v: k for k, v in HEARTBEAT_IDS.items()
        }

        self.fault_log = []   # list of (timestamp, fault_code, node_name)

    # ------------------------------------------------------------------
    # Tick
    # ------------------------------------------------------------------

    def _tick(self, elapsed: float):
        now = time.monotonic()

        self._check_timeouts(now)

        if now - self._last_health >= HEALTH_PERIOD_S:
            self._send_health_status()
            self._last_health = now

        if now - self._last_hb >= HB_PERIOD_S:
            self.send_heartbeat(MSG_MONITOR_HEARTBEAT)
            self._last_hb = now

    # ------------------------------------------------------------------
    # Receive
    # ------------------------------------------------------------------

    def _on_receive(self, msg: CANMessage):
        node_name = self._hb_map.get(msg.arbitration_id)
        if node_name is None:
            return

        nh = self._nodes[node_name]
        nh.last_hb_ts = msg.timestamp
        nh.missed_hbs = 0

        # Decode embedded status from heartbeat byte 1
        if len(msg.data) >= 2:
            raw_status = msg.data[1]
            try:
                new_status = NodeStatus(raw_status)
            except ValueError:
                new_status = NodeStatus.ERROR

            if nh.fault_active and new_status == NodeStatus.OK:
                self._raise_fault(FC_NODE_RECOVER, node_name, 0x0000)
                nh.fault_active = False
                print(f"{Fore.GREEN}[HEALTH] {node_name} recovered{Style.RESET_ALL}")

            nh.status = new_status

    # ------------------------------------------------------------------
    # Fault detection
    # ------------------------------------------------------------------

    def _check_timeouts(self, now: float):
        for name, nh in self._nodes.items():
            age = now - nh.last_hb_ts
            if age > OFFLINE_TIMEOUT and nh.status != NodeStatus.OFFLINE:
                nh.status = NodeStatus.OFFLINE
                if not nh.fault_active:
                    self._raise_fault(FC_NODE_OFFLINE, name, int(age * 100))
                    nh.fault_active = True
                    print(f"{Fore.RED}[HEALTH] FAULT: {name} is OFFLINE "
                          f"(silent {age:.1f}s){Style.RESET_ALL}")
            elif age > HB_TIMEOUT_S and nh.status == NodeStatus.OK:
                nh.missed_hbs += 1
                if nh.missed_hbs >= MAX_MISSED and not nh.fault_active:
                    nh.status = NodeStatus.WARN
                    self._raise_fault(FC_NODE_TIMEOUT, name, nh.missed_hbs)
                    nh.fault_active = True
                    print(f"{Fore.YELLOW}[HEALTH] WARN: {name} missed "
                          f"{nh.missed_hbs} heartbeats{Style.RESET_ALL}")

    def _raise_fault(self, code: int, node_name: str, extra: int):
        nid  = NODE_IDS.get(node_name, 0xFF)
        data = struct.pack("<BBH", code & 0xFF, nid & 0xFF, extra & 0xFFFF)
        self.send(MSG_FAULT_ALERT, data)
        self.fault_log.append((time.monotonic(), code, node_name))

    # ------------------------------------------------------------------
    # Transmit
    # ------------------------------------------------------------------

    def _send_health_status(self):
        order = ["IMU", "GPS", "DISPLAY", "RECORDER"]
        payload = bytes([int(self._nodes[n].status) for n in order])
        # Pad to 6 bytes: [imu, gps, disp, rec, monitor_status=OK, reserved]
        payload += bytes([int(NodeStatus.OK), 0x00])
        self.send(MSG_HEALTH_STATUS, payload)

    # ------------------------------------------------------------------
    # Inspection
    # ------------------------------------------------------------------

    def node_status_summary(self) -> dict:
        return {n: nh.status.name for n, nh in self._nodes.items()}
