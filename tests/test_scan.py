import csv
import io
import json
import math
import unittest
from contextlib import redirect_stderr, redirect_stdout
from dataclasses import replace
from pathlib import Path
from unittest.mock import patch

from lidar_feedback import ScanConfig, WindReading, plan_scan
from lidar_feedback.cli import main

CONFIG_PATH = Path(__file__).resolve().parents[1] / "examples/cross-section.json"


class ScanTests(unittest.TestCase):
    def setUp(self):
        self.config = ScanConfig(**json.loads(CONFIG_PATH.read_text(encoding="utf-8")))

    def test_west_wind_places_plane_to_east_and_alternates_rows(self):
        points = plan_scan(self.config, WindReading(3.2, 270))

        self.assertEqual(len(points), 15)
        for point in points:
            self.assertAlmostEqual(point.position_enu_m[0], 10)
        for index, expected in (
            (0, (23, 1)), (4, (17, 1)), (5, (17, 1.5)), (9, (23, 1.5)),
            (10, (23, 2)), (14, (17, 2)),
        ):
            self.assertAlmostEqual(points[index].position_enu_m[1], expected[0])
            self.assertAlmostEqual(points[index].position_enu_m[2], expected[1])
        self.assertEqual([point.duration_s for point in points], [20] + [5] * 14)

    def test_arbitrary_direction_places_all_points_in_plane(self):
        bearing = 131
        direction = math.radians(bearing + 180)
        points = plan_scan(self.config, WindReading(1.5, bearing))

        for point in points:
            east, north, _ = point.position_enu_m
            downwind_distance = east * math.sin(direction) + (north - 20) * math.cos(direction)
            self.assertAlmostEqual(downwind_distance, 10)

    def test_projection_uses_baseline_heading_pitch_and_roll(self):
        config = replace(
            self.config,
            source_enu_m=(10, 10, 3.5),
            baseline_azimuth_deg=90,
            baseline_elevation_deg=30,
            baseline_roll_deg=90,
            height_offsets_m=(0,),
            samples_per_row=3,
        )
        # Wind from north puts the middle point at (10, 0, 3.5).
        midpoint = plan_scan(config, WindReading(3, 0))[1]
        front = 10 * math.cos(math.radians(30)) + 2 * math.sin(math.radians(30))
        right = 10 * math.sin(math.radians(30)) - 2 * math.cos(math.radians(30))
        self.assertAlmostEqual(midpoint.azimuth_deg, math.degrees(math.atan2(right, front)))
        self.assertAlmostEqual(midpoint.elevation_deg, 0)
        self.assertAlmostEqual(midpoint.range_m, math.hypot(10, 2))

    def test_rejects_azimuth_seam_in_a_sweep(self):
        config = replace(
            self.config,
            source_enu_m=(0, -10, 1.5),
            baseline_azimuth_deg=0,
            height_offsets_m=(0,),
        )
        with self.assertRaisesRegex(ValueError, "azimuth seam"):
            plan_scan(config, WindReading(2, 0))

    def test_cli_reads_one_wind_sample_and_emits_existing_csv_schema(self):
        readings = io.StringIO('{"speed_m_s": 3.2, "wind_from_deg": 270}\nunused\n')
        output = io.StringIO()
        with patch("sys.stdin", readings), redirect_stdout(output):
            self.assertEqual(main([str(CONFIG_PATH)]), 0)
        rows = list(csv.reader(io.StringIO(output.getvalue())))
        self.assertEqual(rows[0], ["az", "el", "duration"])
        self.assertEqual(len(rows), 16)
        self.assertEqual(float(rows[1][2]), 20)
        self.assertEqual(readings.readline(), "unused\n")

    def test_cli_aims_at_a_cross_section_relative_to_the_outlet_range(self):
        range_config = CONFIG_PATH.with_name("cross-section-range.json")
        readings = io.StringIO('{"speed_m_s": 3.2, "wind_from_deg": 270}\n')
        output = io.StringIO()
        with patch("sys.stdin", readings), redirect_stdout(output):
            self.assertEqual(main([str(range_config)]), 0)

        rows = list(csv.reader(io.StringIO(output.getvalue())))
        center_azimuth, center_elevation, _ = map(float, rows[8])
        self.assertAlmostEqual(center_azimuth, math.degrees(math.atan2(10, 20)))
        self.assertAlmostEqual(center_elevation, 0)

    def test_outlet_range_requires_positive_range_and_unambiguous_geometry(self):
        fields = json.loads(CONFIG_PATH.with_name("cross-section-range.json").read_text())
        for overrides in (
            {"outlet_range_m": 0}, {"outlet_range_m": "20"},
            {"baseline_azimuth_deg": 0}, {"baseline_elevation_deg": 90},
        ):
            with self.subTest(overrides=overrides), self.assertRaisesRegex(ValueError, "outlet_range_m"):
                ScanConfig(**(fields | overrides))

    def test_calm_reading_produces_no_path(self):
        reading = io.StringIO('{"speed_m_s": 0, "wind_from_deg": 270}\n')
        output, errors = io.StringIO(), io.StringIO()
        with patch("sys.stdin", reading), redirect_stdout(output), redirect_stderr(errors):
            with self.assertRaises(SystemExit) as raised:
                main([str(CONFIG_PATH)])
        self.assertEqual(raised.exception.code, 2)
        self.assertEqual(output.getvalue(), "")
        self.assertIn("requires positive wind speed", errors.getvalue())


if __name__ == "__main__":
    unittest.main()
