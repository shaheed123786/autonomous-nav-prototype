"""UNO Q Linux-side navigation controller combining encoder + BNO055 telemetry,
RPLIDAR A1 obstacle avoidance, HC-SR04 emergency stop, and waypoint following.

Talks to uno_q_mcu_integrated.ino over USB Serial (`T <l> <r> <yaw_deg> <dist_cm>`
and `CMD <left_pct> <right_pct>` / `STOP`). Includes `--sim` for hardware-free testing.

Requires (real hardware mode): pyserial, rplidar-roboticia
"""
from __future__ import annotations

import argparse
import math
import time
from dataclasses import dataclass
from typing import Iterable, List, Optional, Sequence, Tuple


# --- Chassis geometry & limits (calibrate for your physical robot) ---
WHEEL_RADIUS_M = 0.033      # TODO: measure physical wheel radius
TRACK_WIDTH_M = 0.150       # TODO: measure wheel-to-wheel track width
TICKS_PER_REV = 360         # TODO: encoder ticks per output wheel revolution

MAX_SPEED_MPS = 0.25        # Linear speed corresponding to 100% CMD (m/s)
MAX_PCT = 60                # Cap motor command percentage (-100..100)
MAX_W_RAD_S = 1.5
KP_HEADING = 1.8
WAYPOINT_TOL_M = 0.10

# --- Obstacle & safety thresholds ---
FRONT_HALF_ANGLE_DEG = 25.0
LIDAR_STOP_MM = 450.0
LIDAR_SLOW_MM = 900.0
ULTRASONIC_STOP_CM = 25.0
MCU_STALE_S = 0.5
LIDAR_STALE_S = 0.6

DEFAULT_WAYPOINTS: List[Tuple[float, float]] = [(1.0, 0.0), (1.0, 1.0)]
TERMINAL_STATUSES = {"DONE", "BLOCKED", "MCU_STALE", "LIDAR_STALE"}


def wrap_angle(rad: float) -> float:
    """Wrap angle to (-pi, pi]."""
    return math.atan2(math.sin(rad), math.cos(rad))


@dataclass
class McuTelemetry:
    t: float
    left_ticks: int
    right_ticks: int
    yaw_deg: float
    ultrasonic_cm: float


def parse_telemetry_line(line: str, now: float) -> Optional[McuTelemetry]:
    """Parse `T <left> <right> <yaw_deg> <ultrasonic_cm>` from uno_q_mcu_integrated.ino."""
    parts = line.strip().split()
    if len(parts) != 5 or parts[0] != "T":
        return None
    try:
        return McuTelemetry(
            t=now,
            left_ticks=int(parts[1]),
            right_ticks=int(parts[2]),
            yaw_deg=float(parts[3]),
            ultrasonic_cm=float(parts[4]),
        )
    except ValueError:
        return None


class DeadReckoningPose:
    """Midpoint odometry fusing wheel-encoder displacement with wrapped BNO055 yaw."""

    def __init__(
        self,
        wheel_radius_m: float = WHEEL_RADIUS_M,
        track_width_m: float = TRACK_WIDTH_M,
        ticks_per_rev: int = TICKS_PER_REV,
    ):
        self.m_per_tick = 2.0 * math.pi * wheel_radius_m / ticks_per_rev
        self.track_width_m = track_width_m
        self.x = 0.0
        self.y = 0.0
        self.theta = 0.0
        self._prev_left: Optional[int] = None
        self._prev_right: Optional[int] = None
        self._prev_yaw_rad: Optional[float] = None

    def pose(self) -> Tuple[float, float, float]:
        return self.x, self.y, self.theta

    def update(self, tel: McuTelemetry, use_imu_yaw: bool = True) -> None:
        yaw_rad = wrap_angle(math.radians(tel.yaw_deg))
        if self._prev_left is None or self._prev_right is None:
            self._prev_left = tel.left_ticks
            self._prev_right = tel.right_ticks
            self._prev_yaw_rad = yaw_rad
            return

        dl = (tel.left_ticks - self._prev_left) * self.m_per_tick
        dr = (tel.right_ticks - self._prev_right) * self.m_per_tick
        dist = 0.5 * (dl + dr)

        if use_imu_yaw and self._prev_yaw_rad is not None:
            # Handle 0..360 wraparound smoothly (e.g. 359 deg -> 1 deg = +2 deg).
            dth = wrap_angle(yaw_rad - self._prev_yaw_rad)
        else:
            dth = (dr - dl) / self.track_width_m

        mid_theta = self.theta + 0.5 * dth
        self.x += dist * math.cos(mid_theta)
        self.y += dist * math.sin(mid_theta)
        self.theta = wrap_angle(self.theta + dth)

        self._prev_left = tel.left_ticks
        self._prev_right = tel.right_ticks
        self._prev_yaw_rad = yaw_rad


def front_min_lidar_mm(
    scan: Iterable[Tuple[float, float, float]],
    half_angle_deg: float = FRONT_HALF_ANGLE_DEG,
) -> Optional[float]:
    """Return closest valid LiDAR return (mm) inside the front cone, or None if clear."""
    distances = [
        dist_mm
        for quality, angle_deg, dist_mm in scan
        if quality > 0
        and dist_mm > 0
        and (angle_deg <= half_angle_deg or angle_deg >= 360.0 - half_angle_deg)
    ]
    return min(distances) if distances else None


def velocity_to_wheel_pct(
    v: float,
    w: float,
    track_width_m: float = TRACK_WIDTH_M,
    max_speed_mps: float = MAX_SPEED_MPS,
    max_pct: int = MAX_PCT,
) -> Tuple[int, int]:
    """Convert chassis (v, w) to bounded differential left/right percentage commands."""
    vl = v - 0.5 * w * track_width_m
    vr = v + 0.5 * w * track_width_m
    peak = max(abs(vl), abs(vr), max_speed_mps)
    scale = max_speed_mps / peak
    vl *= scale
    vr *= scale

    left_pct = int(round((vl / max_speed_mps) * 100.0))
    right_pct = int(round((vr / max_speed_mps) * 100.0))
    left_pct = max(-max_pct, min(max_pct, left_pct))
    right_pct = max(-max_pct, min(max_pct, right_pct))
    return left_pct, right_pct


class WaypointController:
    """Computes fail-safe differential motor commands toward sequential (x, y) waypoints."""

    def __init__(self, waypoints: Sequence[Tuple[float, float]]):
        self.waypoints = list(waypoints)
        self.index = 0

    def step(
        self,
        pose: Tuple[float, float, float],
        front_lidar_mm: Optional[float],
        ultrasonic_cm: float,
        mcu_age_s: float,
        lidar_age_s: float,
    ) -> Tuple[int, int, str]:
        if self.index >= len(self.waypoints):
            return 0, 0, "DONE"
        if mcu_age_s > MCU_STALE_S:
            return 0, 0, "MCU_STALE"
        if lidar_age_s > LIDAR_STALE_S:
            return 0, 0, "LIDAR_STALE"
        if 0.0 < ultrasonic_cm <= ULTRASONIC_STOP_CM:
            return 0, 0, "BLOCKED"
        if front_lidar_mm is not None and front_lidar_mm <= LIDAR_STOP_MM:
            return 0, 0, "BLOCKED"

        x, y, th = pose
        gx, gy = self.waypoints[self.index]
        dx, dy = gx - x, gy - y

        if math.hypot(dx, dy) < WAYPOINT_TOL_M:
            self.index += 1
            if self.index >= len(self.waypoints):
                return 0, 0, "DONE"
            return 0, 0, "WAYPOINT"

        err = wrap_angle(math.atan2(dy, dx) - th)
        w = max(-MAX_W_RAD_S, min(MAX_W_RAD_S, KP_HEADING * err))
        v = 0.0 if abs(err) > 1.0 else MAX_SPEED_MPS * max(0.0, math.cos(err))

        if front_lidar_mm is not None and front_lidar_mm < LIDAR_SLOW_MM:
            ratio = (front_lidar_mm - LIDAR_STOP_MM) / (LIDAR_SLOW_MM - LIDAR_STOP_MM)
            v *= max(0.25, min(1.0, ratio))

        left_pct, right_pct = velocity_to_wheel_pct(v, w)
        return left_pct, right_pct, "OK"


def run_sim(obstacle: bool = False, max_seconds: float = 60.0) -> str:
    """Hardware-free simulation verifying telemetry parsing, pose update, and control."""
    dt = 0.05
    t = 0.0
    x = y = th = 0.0
    left_ticks = right_ticks = 0.0
    ticks_per_m = TICKS_PER_REV / (2.0 * math.pi * WHEEL_RADIUS_M)

    est = DeadReckoningPose()
    nav = WaypointController(DEFAULT_WAYPOINTS)
    status = "OK"
    last_print = -1.0

    while t < max_seconds:
        # Simulate obstacle straight ahead at x = 0.85m when --obstacle is set.
        if obstacle and x < 0.85 and abs(wrap_angle(th)) < 0.4:
            front_mm: Optional[float] = max(50.0, (0.85 - x) * 1000.0)
            us_cm = max(5.0, (0.85 - x) * 100.0)
        else:
            front_mm = None
            us_cm = 200.0

        yaw_deg = math.degrees(th) % 360.0
        line = f"T {int(left_ticks)} {int(right_ticks)} {yaw_deg:.1f} {us_cm:.1f}"
        tel = parse_telemetry_line(line, t)
        assert tel is not None
        est.update(tel)

        left_pct, right_pct, status = nav.step(
            est.pose(),
            front_lidar_mm=front_mm,
            ultrasonic_cm=tel.ultrasonic_cm,
            mcu_age_s=0.0,
            lidar_age_s=0.0,
        )

        if t - last_print >= 1.0 or status in TERMINAL_STATUSES:
            last_print = t
            ex, ey, eth = est.pose()
            print(
                f"t={t:5.1f}s est=({ex:.2f},{ey:.2f},{math.degrees(eth):6.1f} deg) "
                f"cmd=({left_pct},{right_pct}) {status}"
            )

        if status in TERMINAL_STATUSES:
            break

        vl = (left_pct / 100.0) * MAX_SPEED_MPS
        vr = (right_pct / 100.0) * MAX_SPEED_MPS
        v = 0.5 * (vl + vr)
        w = (vr - vl) / TRACK_WIDTH_M
        th = wrap_angle(th + w * dt)
        x += v * math.cos(th) * dt
        y += v * math.sin(th) * dt
        left_ticks += vl * dt * ticks_per_m
        right_ticks += vr * dt * ticks_per_m
        t += dt

    print("Sim result:", status)
    return status


def run_hardware(mcu_port: str, lidar_port: str, baud: int = 115200) -> str:
    """Run live closed-loop navigation against UNO Q MCU and RPLIDAR A1."""
    import serial
    from rplidar import RPLidar

    ser = None
    lidar = None
    est = DeadReckoningPose()
    nav = WaypointController(DEFAULT_WAYPOINTS)
    status = "OK"

    try:
        ser = serial.Serial(mcu_port, baud, timeout=0.05)
        lidar = RPLidar(lidar_port, baudrate=baud, timeout=3)

        latest_tel: Optional[McuTelemetry] = None
        last_mcu_t = time.monotonic()

        for scan in lidar.iter_scans():
            now = time.monotonic()
            while ser.in_waiting:
                raw = ser.readline().decode(errors="replace")
                parsed = parse_telemetry_line(raw, now)
                if parsed is not None:
                    latest_tel = parsed
                    last_mcu_t = now
                    est.update(parsed)

            front_mm = front_min_lidar_mm(scan)
            us_cm = latest_tel.ultrasonic_cm if latest_tel is not None else -1.0
            mcu_age = now - last_mcu_t if latest_tel is not None else MCU_STALE_S + 1.0

            left_pct, right_pct, status = nav.step(
                est.pose(),
                front_lidar_mm=front_mm,
                ultrasonic_cm=us_cm,
                mcu_age_s=mcu_age,
                lidar_age_s=0.0,
            )
            ser.write(f"CMD {left_pct} {right_pct}\n".encode())

            if status in TERMINAL_STATUSES:
                break

    except KeyboardInterrupt:
        print("Stopping robot")

    finally:
        if ser is not None:
            for payload in (b"CMD 0 0\n", b"STOP\n"):
                try:
                    ser.write(payload)
                except Exception:
                    pass
            try:
                ser.close()
            except Exception:
                pass

        if lidar is not None:
            for fn in (lidar.stop, lidar.stop_motor, lidar.disconnect):
                try:
                    fn()
                except Exception:
                    pass

    return status


def main() -> None:
    parser = argparse.ArgumentParser(description="UNO Q Navigation Controller")
    parser.add_argument("--sim", action="store_true", help="run built-in simulator")
    parser.add_argument("--obstacle", action="store_true", help="add obstacle in sim mode")
    parser.add_argument("--mcu", default="/dev/ttyACM0", help="UNO Q serial port")
    parser.add_argument("--lidar", default="/dev/ttyUSB0", help="RPLIDAR A1 serial port")
    args = parser.parse_args()

    if args.sim:
        run_sim(obstacle=args.obstacle)
    else:
        run_hardware(args.mcu, args.lidar)


if __name__ == "__main__":
    main()
