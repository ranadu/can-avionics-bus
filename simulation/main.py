"""
CAN Avionics Bus — Main Simulation Entry Point
===============================================
Usage
-----
    python -m simulation.main [--scenario SCENARIO] [--duration SECONDS]

Scenarios
---------
    normal          All nodes running, no faults (default)
    gps_dropout     GPS node stops after 5 s
    imu_recovery    IMU stops at 4 s, recovers at 9 s
    dual_failure    IMU + GPS drop simultaneously at 5 s
    degraded        IMU enters WARN state at 3 s
    late_join       Display node joins 5 s late
"""

import argparse
import sys
import time
import os

# Allow running as `python simulation/main.py` from the project root
sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

from colorama import Fore, Style, init as colorama_init

from simulation.bus.virtual_bus import VirtualBus
from simulation.nodes.imu_node      import IMUNode
from simulation.nodes.gps_node      import GPSNode
from simulation.nodes.display_node  import DisplayNode
from simulation.nodes.recorder_node import RecorderNode
from simulation.nodes.health_monitor import HealthMonitor
import simulation.fault_scenarios as scenarios

colorama_init(autoreset=True)

BANNER = f"""
{Fore.CYAN}╔══════════════════════════════════════════════════════╗
║        CAN Avionics Bus Simulation  v1.0             ║
║        Robert Anadu — Aerospace Portfolio            ║
╚══════════════════════════════════════════════════════╝{Style.RESET_ALL}
"""

STATUS_COLORS = {
    "OK":      Fore.GREEN,
    "WARN":    Fore.YELLOW,
    "ERROR":   Fore.RED,
    "OFFLINE": Fore.RED + Style.BRIGHT,
}


def print_status(monitor: HealthMonitor, bus, recorder, t: float):
    summary = monitor.node_status_summary()
    stats   = bus.stats()
    lines = [
        f"\n{Fore.WHITE}── t = {t:6.1f}s ─────────────────────────────────────────{Style.RESET_ALL}",
    ]
    for name, status in summary.items():
        color = STATUS_COLORS.get(status, "")
        lines.append(f"  {name:<12} {color}{status:<8}{Style.RESET_ALL}")

    lines.append(
        f"  Bus msgs:   sent={stats['sent']}  delivered={stats['delivered']}  "
        f"errors={stats['errors']}"
    )
    lines.append(
        f"  Recorded:   {recorder._msg_count} frames logged"
    )
    faults = len(monitor.fault_log)
    color  = Fore.RED if faults else Fore.GREEN
    lines.append(f"  Faults:     {color}{faults}{Style.RESET_ALL}")
    print("\n".join(lines))


def run(scenario_name: str = "normal", duration: float = 15.0):
    print(BANNER)
    print(f"{Fore.CYAN}Scenario : {scenario_name}  |  Duration : {duration}s{Style.RESET_ALL}\n")

    # ── Bus ──────────────────────────────────────────────────────────
    bus = VirtualBus(name="vcan0", bitrate=1_000_000)
    bus.start()

    # ── Nodes ────────────────────────────────────────────────────────
    imu       = IMUNode(bus)
    gps       = GPSNode(bus)
    display   = DisplayNode(bus)
    recorder  = RecorderNode(bus)
    monitor   = HealthMonitor(bus)

    node_map = {
        "IMU":      imu,
        "GPS":      gps,
        "DISPLAY":  display,
        "RECORDER": recorder,
        "HEALTH":   monitor,
    }

    # ── Fault Scenario ───────────────────────────────────────────────
    if scenario_name == "gps_dropout":
        scenarios.single_node_dropout(node_map)
    elif scenario_name == "imu_recovery":
        scenarios.node_recovery(node_map)
    elif scenario_name == "dual_failure":
        scenarios.dual_node_failure(node_map)
    elif scenario_name == "degraded":
        scenarios.degraded_status(node_map)
    elif scenario_name == "late_join":
        # Display starts late — don't start it with the rest
        del node_map["DISPLAY"]
        scenarios.late_node_join({"DISPLAY": display})
        node_map["DISPLAY"] = display  # keep ref for status

    # ── Start ────────────────────────────────────────────────────────
    print(f"{Fore.WHITE}Starting nodes...{Style.RESET_ALL}")
    start_nodes = [imu, gps, recorder, monitor]
    if scenario_name != "late_join":
        start_nodes.append(display)
    for node in start_nodes:
        node.start()
        print(f"  {Fore.GREEN}✓{Style.RESET_ALL}  {node.name}")

    # ── Main loop ────────────────────────────────────────────────────
    print(f"\n{Fore.WHITE}Running simulation...{Style.RESET_ALL}")
    t_start   = time.monotonic()
    tick_interval = 2.0

    try:
        while True:
            elapsed = time.monotonic() - t_start
            if elapsed >= duration:
                break
            print_status(monitor, bus, recorder, elapsed)
            time.sleep(tick_interval)

    except KeyboardInterrupt:
        print(f"\n{Fore.YELLOW}Interrupted by user.{Style.RESET_ALL}")

    # ── Shutdown ─────────────────────────────────────────────────────
    print(f"\n{Fore.WHITE}Shutting down nodes...{Style.RESET_ALL}")
    for node in [imu, gps, display, recorder, monitor]:
        node.stop()
    bus.stop()
    recorder.close()

    # ── Final Report ─────────────────────────────────────────────────
    elapsed = time.monotonic() - t_start
    stats   = bus.stats()
    print(f"\n{Fore.CYAN}═══ Simulation Complete ════════════════════════════════{Style.RESET_ALL}")
    print(f"  Duration      : {elapsed:.2f}s")
    print(f"  Msgs sent     : {stats['sent']}")
    print(f"  Msgs delivered: {stats['delivered']}")
    print(f"  Bus errors    : {stats['errors']}")
    print(f"  Faults raised : {len(monitor.fault_log)}")
    if monitor.fault_log:
        print(f"\n{Fore.RED}  Fault Log:{Style.RESET_ALL}")
        for ts, code, node in monitor.fault_log:
            print(f"    t={ts - t_start:.2f}s  code=0x{code:02X}  node={node}")

    msg_stats = recorder.message_stats()
    print(f"\n{Fore.CYAN}  Per-ID Message Counts:{Style.RESET_ALL}")
    for can_id in sorted(msg_stats.keys()):
        entry = msg_stats[can_id]
        print(f"    0x{can_id:03X}  count={entry['count']}")

    log_path = os.path.join(os.path.dirname(__file__), "logs", "flight_data.csv")
    print(f"\n  Log file: {log_path}")
    print(f"{Fore.CYAN}════════════════════════════════════════════════════════{Style.RESET_ALL}\n")

    return monitor, bus, recorder


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="CAN Avionics Bus Simulation")
    parser.add_argument(
        "--scenario", default="normal",
        choices=["normal", "gps_dropout", "imu_recovery", "dual_failure",
                 "degraded", "late_join"],
        help="Fault scenario to run"
    )
    parser.add_argument(
        "--duration", type=float, default=15.0,
        help="Simulation duration in seconds (default: 15)"
    )
    args = parser.parse_args()
    run(scenario_name=args.scenario, duration=args.duration)
