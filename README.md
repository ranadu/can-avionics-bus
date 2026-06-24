# CAN Avionics Bus Simulation

A software-simulated distributed avionics network using the **Controller Area Network (CAN)** protocol.  
Five concurrent nodes exchange real-time sensor data over a virtual 1 Mbit/s CAN bus, with priority arbitration, a formal DBC message database, and a heartbeat-based fault monitoring system.

**Author:** Robert Anadu | Aerospace Engineering Portfolio

---

## Overview

| Node | ID | Role | Key Messages |
|------|-----|------|-------------|
| IMU | `0x01` | Producer | Accel @ 100 Hz, Gyro @ 100 Hz |
| GPS | `0x02` | Producer | Position @ 10 Hz, Velocity @ 10 Hz |
| Display | `0x03` | Consumer/Producer | Decodes IMU + GPS; sends status |
| Recorder | `0x04` | Consumer/Producer | Logs every frame to CSV |
| Health Monitor | `0x05` | Supervisor | Fault alerts (highest priority) |

CAN arbitration priority is controlled by message ID assignment — **lower ID wins**.  
The Health Monitor holds IDs `0x001` and `0x010`, guaranteeing its safety messages always pre-empt sensor data.

---

## Architecture

```
┌─────────────┐  ┌─────────────┐  ┌──────────────────┐
│  IMU Node   │  │  GPS Node   │  │  Health Monitor  │
│   0x01      │  │   0x02      │  │     0x05         │
└──────┬──────┘  └──────┬──────┘  └────────┬─────────┘
       │                │                   │
═══════╪════════════════╪═══════════════════╪═══════════
       │          CAN Bus  vcan0  1 Mbit/s  │
═══════╪════════════════╪═══════════════════╪═══════════
       │                │                   │
┌──────┴──────┐  ┌──────┴──────┐
│Display Node │  │Recorder Node│
│   0x03      │  │   0x04      │
└─────────────┘  └─────────────┘
```

---

## Message Database (DBC)

The file `simulation/dbc/avionics.dbc` is a standards-compliant DBC file compatible with:
- Vector CANdb++ / CANalyzer
- PEAK PCAN-View
- Cangaroo (open-source)
- Python `cantools` library

**All 14 messages defined with signals, units, scaling, and value tables.**

Priority-ordered message table:

| CAN ID | Name | DLC | Rate | Sender |
|--------|------|-----|------|--------|
| `0x001` | FAULT_ALERT | 4 | Event | Health Monitor |
| `0x010` | HEALTH_STATUS | 6 | 1 Hz | Health Monitor |
| `0x011` | MONITOR_HEARTBEAT | 2 | 1 Hz | Health Monitor |
| `0x100` | IMU_ACCEL | 8 | 100 Hz | IMU |
| `0x101` | IMU_GYRO | 8 | 100 Hz | IMU |
| `0x102` | IMU_HEARTBEAT | 2 | 1 Hz | IMU |
| `0x200` | GPS_POSITION | 8 | 10 Hz | GPS |
| `0x201` | GPS_VELOCITY | 6 | 10 Hz | GPS |
| `0x202` | GPS_STATUS | 4 | 1 Hz | GPS |
| `0x203` | GPS_HEARTBEAT | 2 | 1 Hz | GPS |
| `0x300` | DISPLAY_STATUS | 3 | 1 Hz | Display |
| `0x301` | DISPLAY_HEARTBEAT | 2 | 1 Hz | Display |
| `0x400` | RECORDER_STATUS | 5 | 1 Hz | Recorder |
| `0x401` | RECORDER_HEARTBEAT | 2 | 1 Hz | Recorder |

---

## Fault Tolerance

The Health Monitor watches for **heartbeats from every node** (all sent at 1 Hz).

| Threshold | Action |
|-----------|--------|
| 2+ missed heartbeats (≥ 2.5 s silence) | Broadcast `FAULT_ALERT` code `0x01` (TIMEOUT) |
| ≥ 5.0 s silence | Upgrade to `0x02` (OFFLINE), update HEALTH_STATUS |
| Next heartbeat after fault | Broadcast `0x10` (RECOVERED) |

### Fault Scenarios

| CLI flag | Description |
|----------|-------------|
| `normal` | All nodes healthy (default) |
| `gps_dropout` | GPS stops at t=5s |
| `imu_recovery` | IMU stops t=4s, recovers t=9s |
| `dual_failure` | IMU + GPS both drop at t=5s |
| `degraded` | IMU sends WARN status without stopping |
| `late_join` | Display node joins 5s late |

---

## Getting Started

### Requirements

- Python 3.11+
- No hardware required — fully software simulated

### Install

```bash
git clone https://github.com/yourusername/can-avionics-bus
cd can-avionics-bus
pip install -r requirements.txt
```

### Run

```bash
# Normal operation
python -m simulation.main

# With a fault scenario
python -m simulation.main --scenario gps_dropout --duration 15

# All scenarios
python -m simulation.main --scenario imu_recovery --duration 20
python -m simulation.main --scenario dual_failure --duration 15
python -m simulation.main --scenario degraded     --duration 10
python -m simulation.main --scenario late_join    --duration 12
```

### Output

- **Console**: real-time node status table, fault alerts in colour
- **CSV log**: `simulation/logs/flight_data.csv` — every CAN frame with timestamp

---

## Project Structure

```
can-avionics-bus/
├── simulation/
│   ├── main.py                  # Entry point + CLI
│   ├── fault_scenarios.py       # Injectable fault scenario library
│   ├── bus/
│   │   └── virtual_bus.py       # Thread-safe in-process CAN bus
│   ├── nodes/
│   │   ├── base_node.py         # Abstract base with thread + heartbeat
│   │   ├── imu_node.py          # 6-DOF IMU @ 100 Hz
│   │   ├── gps_node.py          # GNSS position + velocity @ 10 Hz
│   │   ├── display_node.py      # MFD consumer node
│   │   ├── recorder_node.py     # FDR — logs all frames to CSV
│   │   └── health_monitor.py    # Watchdog supervisor
│   ├── dbc/
│   │   └── avionics.dbc         # Standards-compliant message database
│   └── logs/
│       └── flight_data.csv      # Generated at runtime
└── report/
    └── main.tex                 # Full LaTeX engineering report
```

---

## Bus Load

At 1 Mbit/s with worst-case stuffed frames:

| Message | Rate | Contribution |
|---------|------|-------------|
| IMU_ACCEL + IMU_GYRO | 100 Hz each | ~2.68% |
| GPS messages | 10 Hz | ~0.25% |
| All heartbeats + status | 1 Hz | ~0.07% |
| **Total** | | **~3.0%** |

Well within the recommended <30% industry guideline, leaving capacity for ~10× more nodes.

---

## Signal Encoding

All multi-byte signals are **little-endian (Intel byte order)**, two's complement for signed values.

```
Physical value = raw_value × scale + offset
```

Example — ACCEL_Z:
- Raw: `int16` stored at bytes [4:6] of IMU_ACCEL frame
- Scale: 0.001 m/s²/LSB
- Expected in level flight: ~9810 raw → 9.810 m/s²

---

## Engineering Report

A full LaTeX engineering report is in `report/main.tex`, covering:

- CAN protocol internals (frame structure, arbitration, error detection)
- Network architecture and design decisions
- Complete message database documentation
- Node implementation details with signal equations
- Fault tolerance design rationale
- Quantitative results (bus load, detection latency)
- Future work (STM32 hardware port, ARINC 825, CAN FD)

Compile with:
```bash
cd report && pdflatex main.tex && pdflatex main.tex
```
(Two passes needed for table of contents.)

---

## Why CAN Bus in Avionics?

CAN is used in:
- **ARINC 825** — the aviation industry standard for CAN in commercial aircraft
- **ESA ECSS-E-ST-50-15C** — spacecraft CAN protocol
- UAV autopilots (ArduPilot, PX4 use DroneCAN/UAVCAN)
- Engine monitoring, flight control actuation, cabin management systems

The skills demonstrated here — message ID prioritisation, DBC authoring, heartbeat watchdog design, fault confinement — translate directly to real avionics development roles.

---

## References

1. Bosch GmbH. *CAN Specification Version 2.0*, 1991.
2. ARINC 825. *General Standardization of CAN Bus Protocol for Airborne Use*, 2010.
3. ISO 11898-1:2015. *Controller area network (CAN) — Data link layer and physical signalling*.
4. Corrigan, S. *Introduction to the Controller Area Network (CAN)*. TI Application Report SLOA101B, 2008.
5. ESA/ESTEC. *ECSS-E-ST-50-15C: CANbus extension protocol*, 2015.
