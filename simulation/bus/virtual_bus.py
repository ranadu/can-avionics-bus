import threading
import time
import queue
from dataclasses import dataclass, field
from typing import Callable, List, Optional


@dataclass(order=True)
class CANMessage:
    arbitration_id: int
    data: bytes = field(compare=False)
    timestamp: float = field(compare=False, default_factory=time.monotonic)
    sender: str = field(compare=False, default="")

    def __repr__(self):
        hex_data = " ".join(f"{b:02X}" for b in self.data)
        return (f"[{self.timestamp:.4f}s] ID=0x{self.arbitration_id:03X} "
                f"DLC={len(self.data)} Data=[{hex_data}] from={self.sender}")


class VirtualBus:

    def __init__(self, name: str = "vcan0", bitrate: int = 1_000_000):
        self.name = name
        self.bitrate = bitrate
        self._subscribers: List[tuple] = []
        self._lock = threading.Lock()
        self._queue: queue.PriorityQueue = queue.PriorityQueue()
        self._stats = {"sent": 0, "delivered": 0, "errors": 0}
        self._running = False
        self._dispatch_thread = threading.Thread(
            target=self._dispatch_loop, daemon=True, name="CANBusDispatch"
        )

    def start(self):
        self._running = True
        self._dispatch_thread.start()

    def stop(self):
        self._running = False

    def subscribe(self, node_name: str, callback: Callable[[CANMessage], None]):
        with self._lock:
            self._subscribers.append((node_name, callback))

    def send(self, msg: CANMessage):
        self._queue.put(msg)
        self._stats["sent"] += 1

    def stats(self) -> dict:
        return dict(self._stats)

    def _dispatch_loop(self):
        while self._running:
            try:
                msg = self._queue.get(timeout=0.01)
                with self._lock:
                    recipients = list(self._subscribers)
                for name, cb in recipients:
                    if name != msg.sender:
                        try:
                            cb(msg)
                            self._stats["delivered"] += 1
                        except Exception:
                            self._stats["errors"] += 1
            except queue.Empty:
                continue
