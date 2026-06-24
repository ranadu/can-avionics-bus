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

    def start(self):
        self._running = True
        self._thread.start()

    def stop(self):
        self._running = False

    def join(self, timeout: float = 2.0):
        self._thread.join(timeout=timeout)

    @abstractmethod
    def _tick(self, elapsed: float):
        pass

    def _on_receive(self, msg: CANMessage):
        pass

    def send(self, arbitration_id: int, data: bytes):
        msg = CANMessage(
            arbitration_id=arbitration_id,
            data=data,
            sender=self.name,
        )
        self.bus.send(msg)

    def send_heartbeat(self, hb_id: int):
        self.send(hb_id, bytes([self.node_id & 0xFF, int(self.status)]))

    def _run_loop(self):
        start = time.monotonic()
        while self._running:
            elapsed = time.monotonic() - start
            self._tick(elapsed)
            time.sleep(0.005)
