import math
import unittest

import nav_controller as nc


class NavControllerTests(unittest.TestCase):
    def test_parse_telemetry_valid_and_invalid(self):
        tel = nc.parse_telemetry_line("T 120 -45 359.5 42.1\n", now=10.0)
        self.assertIsNotNone(tel)
        self.assertEqual(tel.left_ticks, 120)
        self.assertEqual(tel.right_ticks, -45)
        self.assertAlmostEqual(tel.yaw_deg, 359.5)
        self.assertAlmostEqual(tel.ultrasonic_cm, 42.1)

        self.assertIsNone(nc.parse_telemetry_line("READY BNO055", now=10.0))
        self.assertIsNone(nc.parse_telemetry_line("T bad data here 1", now=10.0))

    def test_pose_yaw_wraparound_across_zero(self):
        est = nc.DeadReckoningPose(wheel_radius_m=0.05, track_width_m=0.20, ticks_per_rev=100)
        est.update(nc.McuTelemetry(0.0, 0, 0, yaw_deg=358.0, ultrasonic_cm=100.0))
        est.update(nc.McuTelemetry(0.1, 100, 100, yaw_deg=2.0, ultrasonic_cm=100.0))
        x, y, th = est.pose()
        self.assertAlmostEqual(math.degrees(th), 4.0, places=5)
        self.assertGreater(x, 0.30)
        self.assertGreater(y, 0.0)

    def test_obstacle_and_stale_failsafes(self):
        nav = nc.WaypointController([(1.0, 0.0)])

        # Stale MCU telemetry forces stop
        l, r, st = nav.step((0.0, 0.0, 0.0), front_lidar_mm=None, ultrasonic_cm=100.0, mcu_age_s=1.0, lidar_age_s=0.0)
        self.assertEqual((l, r, st), (0, 0, "MCU_STALE"))

        # Ultrasonic close object forces stop
        l, r, st = nav.step((0.0, 0.0, 0.0), front_lidar_mm=2000.0, ultrasonic_cm=15.0, mcu_age_s=0.0, lidar_age_s=0.0)
        self.assertEqual((l, r, st), (0, 0, "BLOCKED"))

        # LiDAR close obstacle forces stop
        l, r, st = nav.step((0.0, 0.0, 0.0), front_lidar_mm=300.0, ultrasonic_cm=-1.0, mcu_age_s=0.0, lidar_age_s=0.0)
        self.assertEqual((l, r, st), (0, 0, "BLOCKED"))

    def test_front_min_lidar_cone(self):
        scan = [
            (15, 5.0, 500.0),
            (15, 350.0, 320.0),
            (15, 180.0, 100.0),  # rear obstacle ignored
            (0, 0.0, 50.0),      # quality 0 ignored
        ]
        self.assertEqual(nc.front_min_lidar_mm(scan), 320.0)

    def test_sim_completes_and_stops_on_obstacle(self):
        self.assertEqual(nc.run_sim(obstacle=False), "DONE")
        self.assertEqual(nc.run_sim(obstacle=True), "BLOCKED")


if __name__ == "__main__":
    unittest.main()
