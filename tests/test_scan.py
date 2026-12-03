import csv
import io
import json
import math
import unittest
from contextlib import redirect_stderr, redirect_stdout
from dataclasses import replace
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest.mock import patch

from lidar_feedback import ScanConfig, WindReading, plan_scan
from lidar_feedback.cli import main
from lidar_feedback.scan import FixedSweep, _site_geometry
from lidar_feedback.scan_record import fixed_scan_geometry, read_scan_record, scan_record, scan_record_path

CONFIG_PATH = Path(__file__).resolve().parents[1] / "examples/cross-section.json"


class ScanTests(unittest.TestCase):
    def setUp(self):
        self.config = ScanConfig(**json.loads(CONFIG_PATH.read_text(encoding="utf-8")), pattern="raster")

    def test_default_bowtie_faces_lidar_and_closes_in_corner_order(self):
        config = replace(self.config, pattern="bowtie")
        for bearing, center in [(180, (0, 30)), (270, (10, 20))]:
            with self.subTest(bearing=bearing):
                points = plan_scan(config, WindReading(0.6, bearing))
                self.assertEqual([point.duration_s for point in points], [5] * 5)
                length = math.hypot(*center)
                normal = tuple(coord / length for coord in center)
                offsets = [(-3, 1.5), (3, 2.5), (3, 1.5), (-3, 2.5), (-3, 1.5)]
                for point, (offset, elevation) in zip(points, offsets):
                    east, north, height = point.position_enu_m
                    self.assertAlmostEqual(east, center[0] + offset * normal[1])
                    self.assertAlmostEqual(north, center[1] - offset * normal[0])
                    self.assertEqual(height, elevation)

    def test_west_wind_places_plane_to_east_and_alternates_rows(self):
        points = plan_scan(self.config, WindReading(3.2, 270))

        self.assertEqual(len(points), 15)
        for point in points:
            self.assertAlmostEqual(point.position_enu_m[0], 10)
        for index, expected in (
            (0, (23, 1.5)), (4, (17, 1.5)), (5, (17, 2)), (9, (23, 2)),
            (10, (23, 2.5)), (14, (17, 2.5)),
        ):
            self.assertAlmostEqual(points[index].position_enu_m[1], expected[0])
            self.assertAlmostEqual(points[index].position_enu_m[2], expected[1])
        self.assertEqual([point.duration_s for point in points], [5] * 15)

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
            source_enu_m=(0, 0, 3.5),
            baseline_azimuth_deg=90,
            baseline_elevation_deg=30,
            baseline_roll_deg=90,
            height_offsets_m=(0,),
            samples_per_row=3,
        )
        # Wind from west puts the middle point at (10, 0, 3.5).
        midpoint = plan_scan(config, WindReading(3, 270))[1]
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
        self.assertEqual(len(rows), 6)
        self.assertEqual(float(rows[1][2]), 5)
        self.assertEqual(readings.readline(), "unused\n")

    def test_cli_aims_at_a_cross_section_relative_to_the_outlet_range(self):
        range_config = CONFIG_PATH.with_name("cross-section-range.json")
        readings = io.StringIO('{"speed_m_s": 3.2, "wind_from_deg": 270}\n')
        output = io.StringIO()
        with patch("sys.stdin", readings), redirect_stdout(output):
            self.assertEqual(main([str(range_config), "--pattern", "raster"]), 0)

        rows = list(csv.reader(io.StringIO(output.getvalue())))
        center_azimuth, center_elevation, _ = map(float, rows[8])
        self.assertAlmostEqual(center_azimuth, math.degrees(math.atan2(10, 20)))
        self.assertAlmostEqual(center_elevation, math.degrees(math.atan2(.5, math.hypot(10, 20))))

    def test_cli_saves_bowtie_with_geometry_overrides_and_preserves_it_on_failure(self):
        with (
            TemporaryDirectory() as directory,
            redirect_stdout(io.StringIO()) as output,
            redirect_stderr(io.StringIO()),
        ):
            path = Path(directory) / "plans" / "bowtie-5m-downwind.csv"
            range_config = CONFIG_PATH.with_name("cross-section-range.json")
            args = [str(range_config), "--outlet-range-m", "2.7", "--downwind-m", "5",
                    "--width-m", "2.4", "--output", str(path)]
            with patch("sys.stdin", io.StringIO('{"speed_m_s": 3.2, "wind_from_deg": 270}\n')):
                self.assertEqual(main(args), 0)
            saved = path.read_text()
            rows = list(csv.reader(io.StringIO(saved)))
            self.assertEqual(rows[0], ["az", "el", "duration"])
            self.assertEqual(len(rows), 6)
            left, right = float(rows[1][0]), float(rows[2][0])
            self.assertAlmostEqual((left + right) / 2, math.degrees(math.atan2(5, 2.7)))
            self.assertAlmostEqual((right - left) / 2, math.degrees(math.atan2(1.2, math.hypot(5, 2.7))))
            config, wind, upwind, outlet_floor = read_scan_record({"path": path, "csv_source": saved})
            self.assertEqual((config.outlet_range_m, config.downwind_m, config.width_m), (2.7, 5, 2.4))
            self.assertEqual(wind, WindReading(3.2, 270))
            self.assertFalse(upwind)
            self.assertTrue(outlet_floor)
            self.assertIsNone(read_scan_record({"path": path, "csv_source": saved + "\n"}))
            self.assertEqual(output.getvalue(), "")
            with patch("sys.stdin", io.StringIO('{"speed_m_s": 0}\n')), self.assertRaises(SystemExit):
                main(args)
            self.assertEqual(path.read_text(), saved)

    def test_bowtie_mirrors_when_downwind_corners_leave_the_forward_region(self):
        config = ScanConfig(**(json.loads(CONFIG_PATH.with_name("cross-section-range.json").read_text()) |
                               dict(outlet_range_m=2.7, downwind_m=5, width_m=2.4)))
        points = plan_scan(config, WindReading(1.4, 47))
        center = tuple((a + b) / 2 for a, b in zip(points[0].position_enu_m, points[1].position_enu_m))
        self.assertAlmostEqual(center[0], 5 * math.sin(math.radians(47)))
        self.assertAlmostEqual(center[1], 2.7 + 5 * math.cos(math.radians(47)))
        self.assertLess(max(abs(point.azimuth_deg) for point in points), 41)

    def test_cli_keeps_the_near_crosswind_bowtie_on_the_plume_side(self):
        with TemporaryDirectory() as directory, redirect_stderr(io.StringIO()) as errors:
            path = Path(directory) / "bowtie.csv"
            args = [str(CONFIG_PATH.with_name("cross-section-range.json")), "--outlet-range-m", "2.82",
                    "--downwind-m", "1", "--width-m", "2.4", "--height-m", "0.5",
                    "--approach-s", "8", "--output", str(path)]
            with patch("sys.stdin", io.StringIO('{"speed_m_s": 0.6, "wind_from_deg": 82}\n')):
                self.assertEqual(main(args), 0)
            motion = {"path": path, "csv_source": path.read_text()}
            saved = read_scan_record(motion)
            self.assertFalse(saved.aim_upwind)
            self.assertEqual(saved.config.approach_duration_s, 8)
            self.assertEqual([float(row["duration"]) for row in csv.DictReader(io.StringIO(motion["csv_source"]))],
                             [8, 5, 5, 5, 5])
            self.assertNotIn("upwind mirror", errors.getvalue())
            points = fixed_scan_geometry(motion)["points"]
            center = tuple((a + b) / 2 for a, b in zip(points[0], points[1]))
            self.assertAlmostEqual(center[0], -math.sin(math.radians(82)))
            self.assertAlmostEqual(center[1], 2.82 - math.cos(math.radians(82)))
            self.assertEqual(min(point[2] for point in points), 0.5)
            self.assertEqual(max(point[2] for point in points), 1.5)

    def test_fixed_start_accepts_one_readback_step_below_zero_and_aims_at_floor(self):
        config = ScanConfig(outlet_range_m=2.82, downwind_m=1, width_m=2.4, height_offsets_m=(0, 1),
                            approach_duration_s=20, segment_duration_s=5)
        points = plan_scan(config, WindReading(.5, 82))
        sweep = FixedSweep(*_site_geometry(config), [p.position_enu_m for p in points],
                           [p.duration_s for p in points])
        with self.assertRaisesRegex(ValueError, "starts below outlet height"):
            sweep(0, (0, -.02))
        origin = (0, -1 / 240)
        self.assertEqual(sweep(0, origin), (0, 0))
        for elapsed in range(41):
            self.assertGreaterEqual(sweep(elapsed, origin)[1], 0)

    def test_fixed_motion_requires_matching_geometry_and_rejects_old_below_outlet_plan(self):
        config = replace(self.config, height_offsets_m=(-.5, .5))
        with TemporaryDirectory() as directory:
            path = Path(directory) / "bowtie.csv"
            csv_source = "az,el,duration\n0,0,1\n"
            motion = {"path": path, "csv_source": csv_source}
            with self.assertRaisesRegex(ValueError, "matching .scan.json"):
                fixed_scan_geometry(motion)
            record = scan_record(config, WindReading(1, 270), csv_source)
            scan_record_path(path).write_text(json.dumps(record))
            geometry = fixed_scan_geometry(motion)
            self.assertEqual(min(p[2] for p in geometry["points"]), config.source_enu_m[2])
            self.assertEqual(max(p[2] for p in geometry["points"]), config.source_enu_m[2] + 1)
            record["geometry"]["height_offsets_m"] = config.height_offsets_m
            record.pop("outlet_floor")
            scan_record_path(path).write_text(json.dumps(record))
            with self.assertRaisesRegex(ValueError, "aims below the outlet"):
                fixed_scan_geometry(motion)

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
