# Autonomous Navigation Controller Prototype

Python differential-drive navigation controller and simulator combining **midpoint dead-reckoning odometry**, **2D LiDAR front-cone obstacle slowdown/stop**, **ultrasonic safety cutoff**, and **stale-telemetry watchdogs**.

> **Status:** Verified in hardware-free simulation (`--sim` and `--sim --obstacle`) and `5/5` unit tests (`test_nav_controller.py`). Chassis geometry constants (`WHEEL_RADIUS_M`, `TRACK_WIDTH_M`, `TICKS_PER_REV`, `MAX_SPEED_MPS`) in `nav_controller.py` are marked `TODO` for physical robot calibration, and live hardware I/O (`--mcu` / `--lidar`) is pending physical bench verification.

---

## Architecture

```text
MCU Telemetry (T <l> <r> <yaw_deg> <dist_cm>) ──▶ DeadReckoningPose (wrapped BNO055 yaw + encoder ticks)
                                                          │
RPLIDAR A1 Scan (front cone mm) ──────────────────────────┼─▶ WaypointController ─▶ CMD <left_pct> <right_pct>
Stale Sensor & Ultrasonic Checks ─────────────────────────┘
```

### Implemented Features
- **`parse_telemetry_line`:** Parses `T <left_ticks> <right_ticks> <yaw_deg> <ultrasonic_cm>` frames and rejects malformed lines cleanly.
- **`DeadReckoningPose`:** Midpoint odometry integrating wheel displacement with wrapped `0..360°` yaw (`wrap_angle`) to handle wraparound across `0°` smoothly.
- **`WaypointController`:** Proportional heading control (`KP_HEADING`), turn-in-place for large heading errors, proportional slowdown ramp before `LIDAR_STOP_MM`, and fail-safe stops (`BLOCKED`, `MCU_STALE`, `LIDAR_STALE`, `DONE`).
- **Built-in Simulator (`--sim`):** Hardware-free kinematics loop testing waypoint completion and obstacle stopping.

---

## Repository Structure

```text
autonomous-nav-prototype/
├── nav_controller.py        # Pose estimator, waypoint controller, simulator, and hardware serial/LiDAR runner
├── test_nav_controller.py   # Unit tests (telemetry, yaw wraparound, failsafes, LiDAR cone, simulator)
├── requirements.txt         # Optional dependencies for physical hardware mode
├── .gitignore
└── README.md
```

---

## Quick Start (No Hardware Needed)

Run unit tests (uses Python standard library only):
```bash
python -m unittest -v test_nav_controller.py
```

Run built-in simulator:
```bash
python nav_controller.py --sim
python nav_controller.py --sim --obstacle
```

### Physical Hardware Mode (Requires Calibration & Dependencies)
```bash
pip install -r requirements.txt
# Calibrate WHEEL_RADIUS_M, TRACK_WIDTH_M, TICKS_PER_REV, MAX_SPEED_MPS in nav_controller.py first
python nav_controller.py --mcu /dev/ttyACM0 --lidar /dev/ttyUSB0
```
