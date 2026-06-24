"""
Fault Scenarios
===============
A catalogue of injectable fault scenarios used to validate the health
monitor's detection and recovery logic.

Each scenario is a function that accepts the list of active nodes and a
delay (in seconds from simulation start) after which it fires.

Scenarios
---------
1. single_node_dropout     — stops the GPS node mid-flight
2. node_recovery           — stops then restarts the IMU node
3. dual_node_failure       — drops both IMU and GPS simultaneously
4. degraded_status         — sets IMU status to WARN without stopping it
5. late_node_join          — starts the Display node 5 s after the others
"""

import time
import threading
from colorama import Fore, Style


def _delayed(fn, delay_s: float):
    def _runner():
        time.sleep(delay_s)
        fn()
    t = threading.Thread(target=_runner, daemon=True)
    t.start()
    return t


# ------------------------------------------------------------------
# Scenario 1: GPS dropout
# ------------------------------------------------------------------

def single_node_dropout(nodes: dict, delay_s: float = 5.0):
    """Stop the GPS node after `delay_s` seconds."""
    def _do():
        print(f"\n{Fore.MAGENTA}[SCENARIO] GPS node dropout injected at t={delay_s}s{Style.RESET_ALL}")
        nodes["GPS"].stop()
    return _delayed(_do, delay_s)


# ------------------------------------------------------------------
# Scenario 2: IMU node recovery
# ------------------------------------------------------------------

def node_recovery(nodes: dict, stop_at: float = 4.0, restart_at: float = 9.0):
    """Stop IMU at stop_at, restart it at restart_at."""
    def _stop():
        print(f"\n{Fore.MAGENTA}[SCENARIO] IMU dropout injected at t={stop_at}s{Style.RESET_ALL}")
        nodes["IMU"].stop()

    def _restart():
        print(f"\n{Fore.GREEN}[SCENARIO] IMU restarted at t={restart_at}s{Style.RESET_ALL}")
        nodes["IMU"]._running = True
        import threading
        nodes["IMU"]._thread = threading.Thread(
            target=nodes["IMU"]._run_loop, daemon=True, name="IMU"
        )
        nodes["IMU"]._thread.start()

    _delayed(_stop, stop_at)
    _delayed(_restart, restart_at)


# ------------------------------------------------------------------
# Scenario 3: Dual node failure
# ------------------------------------------------------------------

def dual_node_failure(nodes: dict, delay_s: float = 5.0):
    """Drop both IMU and GPS at the same time."""
    def _do():
        print(f"\n{Fore.RED}[SCENARIO] DUAL FAILURE: IMU + GPS dropout at t={delay_s}s{Style.RESET_ALL}")
        nodes["IMU"].stop()
        nodes["GPS"].stop()
    return _delayed(_do, delay_s)


# ------------------------------------------------------------------
# Scenario 4: Degraded status (WARN without dropout)
# ------------------------------------------------------------------

def degraded_status(nodes: dict, delay_s: float = 3.0):
    """Set IMU status to WARN — heartbeats keep coming but status byte changes."""
    from simulation.nodes.base_node import NodeStatus

    def _do():
        print(f"\n{Fore.YELLOW}[SCENARIO] IMU degraded (WARN) at t={delay_s}s{Style.RESET_ALL}")
        nodes["IMU"].status = NodeStatus.WARN

    return _delayed(_do, delay_s)


# ------------------------------------------------------------------
# Scenario 5: Late node join
# ------------------------------------------------------------------

def late_node_join(nodes: dict, delay_s: float = 5.0):
    """Start the Display node late — health monitor should initially flag it."""
    def _do():
        print(f"\n{Fore.CYAN}[SCENARIO] DISPLAY node joining late at t={delay_s}s{Style.RESET_ALL}")
        nodes["DISPLAY"].start()
    return _delayed(_do, delay_s)
