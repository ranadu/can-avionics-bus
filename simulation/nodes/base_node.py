"""
BaseNode — abstract base class for all avionics CAN nodes.

Provides:
  - Thread-based run loop with configurable cycle time
  - send() helper that stamps the sender field
  - Heartbeat transmission skeleton
  - Status enum (OK / WARN / ERROR / OFFLINE)
"""

import threading
import time
from abc import ABC, abstractmethod
from enum import IntEnum

from simulation.bus.virtual_bus import VirtualBus, CANMessage


class NodeStatus(IntEnum):
    OK      = 0x00
    WARN    = 0x01
    ERROR   = 0x02
    OFFLINE = 0xFF


class BaseNode(ABC):

    def __init__(self, node_id: int, name: str, bus: VirtualBus):
        self.node_id  = node_id
        self.name     = name
        self.bus      = bus
        self.status   = NodeStatus.OK
        self._running = False
        self._thread  = threading.Thread(
            target=self._run_loop, daemon=True, name=name
        )
        bus.subscribe(name, self._on_receive)

    # ------------------------------------------------------------------
    # Lifecycle
    # ------------------------------------------------------------------

    def start(self):
        self._running = True
        self._thread.start()

    def stop(self):
        self._running = False

    def join(self, timeout: float = 2.0):
        self._thread.join(timeout=timeout)

    # ------------------------------------------------------------------
    # Subclass interface
    # ------------------------------------------------------------------

    @abstractmethod
    def _tick(self, elapsed: float):
        """Called every cycle. elapsed = seconds since node started."""

    def _on_receive(self, msg: CANMessage):
        """Override in subclasses that need to read the bus."""

    # ------------------------------------------------------------------
    # Helpers
    # ------------------------------------------------------------------

    def send(self, arbitration_id: int, data: bytes):
        msg = CANMessage(
            arbitration_id=arbitration_id,
            data=data,
            sender=self.name,
        )
        self.bus.send(msg)

    def send_heartbeat(self, hb_id: int):
        """Standard 2-byte heartbeat: [node_id, status]."""
        self.send(hb_id, bytes([self.node_id & 0xFF, int(self.status)]))

    # ------------------------------------------------------------------
    # Internal
    # ------------------------------------------------------------------

    def _run_loop(self):
        start = time.monotonic()
        while self._running:
            elapsed = time.monotonic() - start
            self._tick(elapsed)
            time.sleep(0.005)   # 5 ms base tick — nodes throttle internally
