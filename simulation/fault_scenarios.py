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


def single_node_dropout(nodes: dict, delay_s: float = 5.0):
    def _do():
        print(f"\n{Fore.MAGENTA}[SCENARIO] GPS dropout at t={delay_s}s{Style.RESET_ALL}")
        nodes["GPS"].stop()
    return _delayed(_do, delay_s)


def node_recovery(nodes: dict, stop_at: float = 4.0, restart_at: float = 9.0):
    def _stop():
        print(f"\n{Fore.MAGENTA}[SCENARIO] IMU dropout at t={stop_at}s{Style.RESET_ALL}")
        nodes["IMU"].stop()

    def _restart():
        print(f"\n{Fore.GREEN}[SCENARIO] IMU restarted at t={restart_at}s{Style.RESET_ALL}")
        nodes["IMU"]._running = True
        nodes["IMU"]._thread = threading.Thread(
            target=nodes["IMU"]._run_loop, daemon=True, name="IMU"
        )
        nodes["IMU"]._thread.start()

    _delayed(_stop, stop_at)
    _delayed(_restart, restart_at)


def dual_node_failure(nodes: dict, delay_s: float = 5.0):
    def _do():
        print(f"\n{Fore.RED}[SCENARIO] IMU + GPS dropout at t={delay_s}s{Style.RESET_ALL}")
        nodes["IMU"].stop()
        nodes["GPS"].stop()
    return _delayed(_do, delay_s)


def degraded_status(nodes: dict, delay_s: float = 3.0):
    from simulation.nodes.base_node import NodeStatus

    def _do():
        print(f"\n{Fore.YELLOW}[SCENARIO] IMU degraded at t={delay_s}s{Style.RESET_ALL}")
        nodes["IMU"].status = NodeStatus.WARN

    return _delayed(_do, delay_s)


def late_node_join(nodes: dict, delay_s: float = 5.0):
    def _do():
        print(f"\n{Fore.CYAN}[SCENARIO] DISPLAY joining at t={delay_s}s{Style.RESET_ALL}")
        nodes["DISPLAY"].start()
    return _delayed(_do, delay_s)
