import math
import unittest
from contextlib import nullcontext
from dataclasses import asdict
from pathlib import Path
from threading import Event
from unittest.mock import patch

from lidar_feedback import WindReading
from lidar_feedback.downwind import DownwindScanConfig, DownwindSweep, wind_targets
from lidar_feedback.thies import WindSample, _telegrams


class DownwindTests(unittest.TestCase):
    def setUp(self):
        self.config = DownwindScanConfig((0, 20, 2), (0, 0, 2), 0, 0, 5, 15, "/dev/test")

    def assertPoint(self, position, east, north):
        self.assertAlmostEqual(position[0], east)
        self.assertAlmostEqual(position[1], north)
        self.assertEqual(position[2], 2)

    def test_existing_schedule_advances_from_near_to_far_while_line_pivots(self):
        sweep = DownwindSweep(self.config, [5, 2, 3], lambda: None)
        west = WindReading(4, 270)
        south = WindReading(2, 180)
        self.assertPoint(sweep.position(5, west), 5, 20)
        self.assertPoint(sweep.position(7.5, west), 10, 20)
        self.assertPoint(sweep.position(7.5, south), 0, 30)
        self.assertPoint(sweep.position(10, south), 0, 35)

    def test_one_csv_row_uses_whole_duration_for_traverse(self):
        sweep = DownwindSweep(self.config, [10], lambda: None)
        west = WindReading(4, 270)
        self.assertPoint(sweep.position(0, west), 5, 20)
        self.assertPoint(sweep.position(10, west), 15, 20)

    def test_live_targets_start_from_mount_and_use_latest_bearing(self):
        wind = WindSample(100, WindReading(4, 270))
        sweep = DownwindSweep(self.config, [5, 5], lambda: wind)
        with patch("lidar_feedback.downwind.monotonic", return_value=100.1):
            self.assertAlmostEqual(sweep(0, (-10, 0))[0], -10)
            self.assertAlmostEqual(sweep(7.5, (-10, 0))[0], math.degrees(math.atan2(10, 20)))
            wind = WindSample(100.1, WindReading(2, 180))
            self.assertAlmostEqual(sweep(7.5, (-10, 0))[0], 0)
        with patch("lidar_feedback.downwind.monotonic", return_value=103):
            with self.assertRaisesRegex(RuntimeError, "No recent usable wind"):
                sweep(8, (-10, 0))

    def test_live_range_config_survives_acquisition_settings_and_uses_sensor_heading(self):
        config = DownwindScanConfig(
            far_m=10, wind_port="/dev/test", wind_north_deg=90, outlet_range_m=20,
            baseline_elevation_deg=30,
        )
        # lidarmove serializes this configuration before handing it to the mount worker.
        restored = DownwindScanConfig(**asdict(config))
        wind = WindSample(100, WindReading(4, 270))
        stream = nullcontext(lambda: wind)
        with patch("lidar_feedback.downwind.monotonic", return_value=100), patch(
            "lidar_feedback.downwind.stream_thies_wind", return_value=stream,
        ) as reader, wind_targets(restored, [10], Event()) as sweep:
            azimuth, elevation = sweep(0, (0, 0))
            self.assertAlmostEqual(azimuth, 0)
            self.assertAlmostEqual(elevation, 0)
            azimuth, elevation = sweep(5, (0, 0))
            self.assertAlmostEqual(azimuth, math.degrees(math.atan2(5, 20)))
            self.assertAlmostEqual(elevation, 0)
            self.assertAlmostEqual(sweep.position(5, wind.reading)[2], 10)
        reader.assert_called_once_with(Path(config.wind_reader), "/dev/test", 9600, 90)

    def test_live_scan_mirrors_rearward_path_and_holds_on_side_change(self):
        config = DownwindScanConfig(outlet_range_m=2.7, far_m=5, wind_port="/dev/test")
        sample = WindSample(100, WindReading(1.4, 47))
        sweep = DownwindSweep(config, [5], lambda: sample)
        with patch("lidar_feedback.downwind.monotonic", return_value=100.5):
            self.assertAlmostEqual(sweep(0, (0, 0))[0], 0)
            self.assertAlmostEqual(sweep(5, (0, 0))[0], 30.9, delta=.1)
            sample = WindSample(100.1, WindReading(1.4, 270))
            self.assertIsNone(sweep(4, (0, 0)))
            sample = WindSample(100.2, WindReading(1.4, 0))
            self.assertAlmostEqual(sweep(5, (0, 0))[0], 0)

    def test_live_scan_keeps_forward_path_downwind_in_slightly_approaching_wind(self):
        config = DownwindScanConfig(outlet_range_m=2.82, far_m=1, wind_port="/dev/test")
        wind = WindReading(.6, 82)
        sweep = DownwindSweep(config, [5], lambda: WindSample(100, wind))
        with patch("lidar_feedback.downwind.monotonic", return_value=100):
            self.assertAlmostEqual(sweep(0, (0, 0))[0], 0)
            east = -math.sin(math.radians(82))
            north = 2.82 - math.cos(math.radians(82))
            self.assertAlmostEqual(sweep(5, (0, 0))[0], math.degrees(math.atan2(east, north)))
        self.assertFalse(sweep.aim_upwind)

    def test_live_scan_rejects_start_below_outlet_even_in_calm(self):
        config = DownwindScanConfig(outlet_range_m=2.7, far_m=5, wind_port="/dev/test",
                                   baseline_elevation_deg=-18, baseline_roll_deg=30)
        sweep = DownwindSweep(config, [2, 5], lambda: WindSample(100, WindReading(0)))
        with patch("lidar_feedback.downwind.monotonic", return_value=100):
            with self.assertRaisesRegex(ValueError, "starts below outlet height"):
                sweep(0, (0, -1))
            self.assertIsNone(sweep(0, (0, -1 / 240)))

    def test_live_calm_holds_and_light_wind_uses_the_existing_schedule(self):
        sample = WindSample(100, WindReading(0))
        with patch("lidar_feedback.downwind.monotonic", return_value=100), patch(
            "lidar_feedback.downwind.stream_thies_wind", return_value=nullcontext(lambda: sample),
        ), wind_targets(self.config, [10], Event()) as sweep:
            self.assertIsNone(sweep(0, (-10, 0)))
            sample = WindSample(100, WindReading(.01, 270))
            self.assertAlmostEqual(sweep(5, (-10, 0))[0], math.degrees(math.atan2(10, 20)))
            sample = WindSample(100, WindReading(0))
            self.assertIsNone(sweep(8, (-10, 0)))

    def test_consecutive_serial_frames_keep_the_next_start_byte(self):
        stop = Event()

        class Serial:
            in_waiting = 12

            def read(self, _):
                stop.set()
                return b"\x02first\x03\x02second\x03"

        self.assertEqual(list(_telegrams(Serial(), stop)), [b"first", b"second"])
