"""Physics checks with analytic expectations and optional replay of AM5N bench data."""

import importlib.util
import json
import math
import unittest
from contextlib import nullcontext
from dataclasses import asdict, replace
from pathlib import Path
from tempfile import TemporaryDirectory
from time import monotonic
from types import SimpleNamespace
from unittest.mock import patch

if importlib.util.find_spec("numpy") is None:
    raise unittest.SkipTest("Install the sim extra to run the numerical simulator checks.")
import itertools

import numpy as np

from lidar_feedback.scan import ScanConfig, WindReading, plan_scan
from lidar_feedback.scan_record import scan_record, scan_record_path
from lidar_feedback.simulator.config import Experiment
from lidar_feedback.simulator.model import Simulation
from lidar_feedback.simulator.mount import (
    PERIOD,
    SIDEREAL_DEG_S,
    Mount,
    Scan,
    body_ray,
    inverse,
    pointing,
)
from lidar_feedback.simulator.observation import GATE_M, Observation
from lidar_feedback.simulator.plume import Plume
from lidar_feedback.simulator.preview import field_experiment, recorded_experiment
from lidar_feedback.simulator.tracking import PlumeTrack
from lidar_feedback.thies import WindSample

ROOT = Path(__file__).resolve().parents[1]
ASTRO = ROOT / ".deps" / "astromount"


class MountTests(unittest.TestCase):
    def test_recorded_pose_and_coupled_rotations(self):
        np.testing.assert_allclose(inverse(1, 1), (1.0001522971, -0.9998476797), atol=1e-9)
        # Plate yaw about down, followed by lower pitch about the fixed right axis.
        np.testing.assert_allclose(
            body_ray(30, -45), (math.sqrt(3 / 8), math.sqrt(0.5), -math.sqrt(0.125))
        )
        for az, el in ((30.0, 45.0), (-60.0, -25.0), (359.0, 9.0)):
            np.testing.assert_allclose(
                pointing(body_ray(*inverse(az, el))), ((az + 180) % 360 - 180, el)
            )
        with self.assertRaisesRegex(ValueError, "front-facing"):
            inverse(110, 0)

    def test_controller_rate_ceiling_quantization_deadband_and_lag(self):
        mount = Mount()
        mount.update_command((40, 40), False)
        capped = math.floor(3 / SIDEREAL_DEG_S * 100) / 100 * SIDEREAL_DEG_S
        np.testing.assert_allclose(mount.command, (capped, -capped))
        mount.advance(PERIOD)
        np.testing.assert_allclose(mount.joints, (capped * PERIOD, -capped * PERIOD))
        mount.update_command(pointing(body_ray(*mount.joints)), True)
        np.testing.assert_array_equal(mount.command, 0)
        lagged = Mount(tau_s=0.2)
        lagged.command[:] = 1.0
        lagged.advance(0.1)
        np.testing.assert_allclose(lagged.joints, 0.1 - 0.2 * (1 - math.exp(-0.5)))

    def test_surveyed_raster_endpoints_and_plane_coordinates(self):
        cfg = Experiment(
            mode="raster",
            separation_m=32,
            outlet_bearing_deg=25,
            baseline_elevation_deg=7,
            baseline_roll_deg=16,
        )
        scan = Scan(cfg)
        self.assertAlmostEqual(np.linalg.norm(scan.source - scan.lidar), 32)
        self.assertEqual(scan.source[2], scan.lidar[2])
        for t, target in zip(scan.times[1:], scan.path):
            ray = scan.world_ray(inverse(*scan.target(t)))
            hit = scan.intersection(ray)
            np.testing.assert_allclose(scan.lidar + hit[0] * ray, target, atol=1e-10)
        self.assertIsNone(scan.intersection(scan.cross))
        self.assertIsNone(scan.intersection(-scan.normal))

    def test_downwind_traverse_uses_world_distance(self):
        cfg = Experiment(mode="downwind", wind_enu_m_s=(0, -2, 1), outlet_bearing_deg=90)
        scan = Scan(cfg)
        t = cfg.approach_s + cfg.traverse_s / 2
        ray = scan.world_ray(inverse(*scan.target(t)))
        midpoint = scan.source + scan.normal * (cfg.near_m + cfg.far_m) / 2
        np.testing.assert_allclose(
            ray, (midpoint - scan.lidar) / np.linalg.norm(midpoint - scan.lidar), atol=1e-12
        )

    def test_bowtie_replay_faces_lidar_and_reports_true_downwind_offset(self):
        cfg = Experiment(mode="bowtie", separation_m=2.7, section_m=5,
                         wind_enu_m_s=(.6, 0, 0), approach_s=.2, segment_s=.15,
                         release_s=0, tail_s=0)
        sim = Simulation(cfg)
        scan = sim.scan
        np.testing.assert_allclose(scan.center, (5, 2.7, cfg.height_m + cfg.height_span_m / 2))
        np.testing.assert_allclose(scan.normal, np.array([5, 2.7, 0]) / math.hypot(5, 2.7))
        self.assertEqual(len(scan.path), 5)
        self.assertAlmostEqual(sim.frame()["downwind_m"], 5)
        for t, position in zip(scan.times[1:], scan.path):
            ray = scan.world_ray(scan.solve(*scan.target(t)))
            hit = scan.intersection(ray)
            np.testing.assert_allclose(scan.lidar + hit[0] * ray, position, atol=1e-10)
        while not sim.done:
            sim.advance()
        self.assertAlmostEqual(sim.mount_end, .8)
        self.assertEqual(sim.mount_state, "duration elapsed")

    def test_field_preview_replays_single_row_sweep_with_surveyed_vertical_offset(self):
        cfg = Experiment(
            mode="downwind", start_pointing="baseline", baseline_azimuth_deg=0,
            baseline_elevation_deg=30, separation_m=10 * math.sqrt(3), near_m=0, far_m=5,
            approach_s=0, traverse_s=2, wind_enu_m_s=(3, 0, 0),
            field_preview=dict(period_s=.05, timeout_s=2, kp=1, speed_limit_deg_s=1,
                               deadband_deg=.01, settle_samples=4, outlet_height_offset_m=10),
        )
        restored = Experiment(**json.loads(json.dumps(asdict(cfg))))
        sim = Simulation(restored)
        self.assertEqual(sim.metadata()["period"], .05)
        self.assertEqual(sim.metadata()["duration"], 2)
        self.assertEqual(sim.mount.speed_limit, 1)
        np.testing.assert_allclose(sim.scan.source - sim.scan.lidar, (0, 10 * math.sqrt(3), 10))
        np.testing.assert_allclose(sim.scan.path[-1], sim.scan.source + (5, 0, 0))
        sim.advance()
        self.assertEqual(sim.t, .05)

    def test_lidarmove_csv_interpolation_and_timeout(self):
        sim = Simulation(
            Experiment(
                mode="csv",
                start_pointing="baseline",
                path_csv="az,el,duration\n80,0,1\n",
                mass_rate_mg_s=0,
                release_s=0,
                tail_s=0,
            )
        )
        np.testing.assert_allclose(sim.scan.target(0.25), (20.0, 0.0))
        while not sim.done:
            sim.advance()
        self.assertEqual(sim.mount_state, "timed out")
        self.assertEqual(sim.mount_end, 31)
        self.assertLess(sim.samples[-1].actual_az_deg, 80)

    @unittest.skipUnless(
        (ASTRO / "combined-pointing-2026-09-10.jsonl").exists(), "optional astromount bench checkout"
    )
    def test_independent_recorded_joint_command_replay(self):
        log = (ASTRO / "combined-pointing-2026-09-10.jsonl").read_text().splitlines()
        rows = [r for line in log if "time" in (r := json.loads(line))]
        mount = Mount()
        mount.joints[:] = rows[0]["joints"]
        errors = []
        for a, b in itertools.pairwise(rows):
            raw = np.array(b["previous_command_deg_s"])
            mount.command = (
                np.sign(raw) * np.floor(np.abs(raw) / SIDEREAL_DEG_S * 100) / 100 * SIDEREAL_DEG_S
            )
            mount.advance(b["time"] - a["time"])
            errors.append(mount.joints - b["joints"])
        rmse = np.sqrt(np.mean(np.square(errors), axis=0))
        np.testing.assert_allclose(rmse, [0.008309, 0.008780], atol=0.000015)

    @unittest.skipUnless(
        (ASTRO / "astromount_kinematics.py").exists(), "optional astromount reference checkout"
    )
    def test_fidelity_to_upstream_kinematics(self):
        spec = importlib.util.spec_from_file_location(
            "reference_kinematics", ASTRO / "astromount_kinematics.py"
        )
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
        reference = module.Pointing(1, -1)
        for joints in np.random.default_rng(7).uniform(-85, 85, (200, 2)):
            np.testing.assert_allclose(body_ray(*joints), reference.direction(*joints), atol=1e-13)
            target = reference.forward(*joints)
            np.testing.assert_allclose(inverse(*target), reference.inverse(*target), atol=1e-12)


class FieldPreviewTests(unittest.TestCase):
    controller = SimpleNamespace(period=.1, timeout=30, kp=.5, speed_limit=3,
                                 deadband=.01, settle_samples=3)

    def test_wind_replay_spray_spreads_around_vertical_launch_and_downwind_drift(self):
        wind = WindReading(2.3, 40)
        motion = {
            "targets": [{"duration_s": 5}, {"duration_s": 5}],
            "wind_scan": {"outlet_range_m": 20, "far_m": 15, "wind_port": "/dev/test"},
        }
        with patch("lidar_feedback.downwind.stream_thies_wind",
                   return_value=nullcontext(lambda: WindSample(monotonic(), wind))):
            cfg = field_experiment(motion, self.controller, None)
        self.assertEqual(cfg.release_s, 10)
        self.assertEqual(cfg.outlet_velocity_enu_m_s[:2], (0.0, 0.0))
        self.assertGreater(cfg.outlet_velocity_enu_m_s[2], 0.0)
        np.testing.assert_allclose(cfg.wind_enu_m_s, (-1.4784115023, -1.7619022192, 0.0))
        spray = Plume(replace(cfg, release_s=.02))
        spray.advance(0, 4)
        wind_east, wind_north, _ = cfg.wind_enu_m_s
        crosswind = np.array([-wind_north, wind_east]) / wind.speed_m_s
        self.assertGreater(np.std(spray.airborne[:, :2] @ crosswind), .25)
        center = spray.airborne.mean(axis=0)
        spray.advance(4, 5)
        np.testing.assert_allclose(spray.airborne.mean(axis=0) - center, cfg.wind_enu_m_s, atol=.02)

        cfg = replace(cfg, parcels=1, outlet_radius_m=0, release_s=.02, diffusivity_m2_s=0)
        plume = Plume(cfg)
        plume.advance(0, .011)
        initial = plume.airborne[0] - cfg.source
        self.assertGreater(initial[2], 100 * np.linalg.norm(initial[:2]))
        plume.advance(.011, 4)
        start = plume.airborne[0].copy()
        plume.advance(4, 5)
        np.testing.assert_allclose(plume.airborne[0] - start, cfg.wind_enu_m_s, atol=.001)

        calm = Plume(replace(cfg, wind_enu_m_s=(0, 0, 0)))
        calm.advance(0, 5)
        np.testing.assert_array_equal(calm.airborne[0, :2], cfg.source[:2])
        self.assertGreater(calm.airborne[0, 2], cfg.source[2])

    def test_wind_replay_stops_before_reaching_a_fast_scan_endpoint(self):
        wind = WindReading(2.3, 270)
        motion = {
            "targets": [{"duration_s": .25}],
            "wind_scan": {"outlet_range_m": 20, "far_m": 15, "wind_port": "/dev/test"},
        }
        with patch("lidar_feedback.downwind.stream_thies_wind",
                   return_value=nullcontext(lambda: WindSample(monotonic(), wind))):
            cfg = field_experiment(motion, self.controller, None)
        sim = Simulation(cfg)
        for _ in range(2):
            sim.advance()
        last_target = sim.target
        sim.advance()
        self.assertTrue(sim.done)
        self.assertEqual(sim.mount_state, "duration elapsed")
        self.assertEqual(sim.mount_end, .25)
        self.assertEqual(sim.target, last_target)
        self.assertGreater(sim.samples[-1].actual_az_deg, 0)
        self.assertLess(sim.samples[-1].actual_az_deg, last_target[0])
        np.testing.assert_array_equal(sim.mount.rates, 0)

    def test_waypoint_replay_uses_only_waypoint_data(self):
        frame = SimpleNamespace(forward=lambda az, el: (az, el), inverse=lambda az, el: (az, el))
        cfg = field_experiment(
            {"targets": [{"azimuth": 5, "elevation": 2, "duration_s": 3}]},
            self.controller, frame,
        )
        self.assertEqual(cfg.path_csv, "az,el,duration\n5,2,3\n")
        self.assertEqual(cfg.separation_m, 0)
        self.assertEqual(cfg.wind_enu_m_s, (0, 0, 0))
        self.assertFalse(cfg.has_release)

    def test_fixed_waypoint_preview_uses_the_planners_wind_and_plane(self):
        config = ScanConfig(outlet_range_m=2.7, downwind_m=5, width_m=2.4,
                            height_offsets_m=(-.5, .5), approach_duration_s=1, segment_duration_s=1)
        wind = WindReading(1.4, 47)
        waypoints = plan_scan(config, wind)
        text = "az,el,duration\n" + "".join(
            f"{p.azimuth_deg},{p.elevation_deg},{p.duration_s}\n" for p in waypoints
        )
        frame = SimpleNamespace(forward=lambda az, el: (az, el), inverse=lambda az, el: (az, el))
        with TemporaryDirectory() as directory:
            path = Path(directory) / "bowtie.csv"
            scan_record_path(path).write_text(json.dumps(scan_record(config, wind, text)))
            cfg = field_experiment(dict(path=path, csv_source=text, targets=[
                dict(azimuth=p.azimuth_deg, elevation=p.elevation_deg, duration_s=p.duration_s)
                for p in waypoints
            ]), self.controller, frame)
        sim = Simulation(Experiment(**json.loads(json.dumps(asdict(cfg)))))
        self.assertTrue(cfg.has_release)
        self.assertEqual(cfg.release_s, 5)
        self.assertEqual(cfg.outlet_velocity_enu_m_s, (0, 0, 1))
        east, north = np.sin(np.deg2rad(47)), np.cos(np.deg2rad(47))
        np.testing.assert_allclose(cfg.wind_enu_m_s, (-1.4 * east, -1.4 * north, 0))
        np.testing.assert_allclose(sim.scan.center, (5 * east, 2.7 + 5 * north, cfg.height_m + .5))
        np.testing.assert_allclose(sim.scan.path[0][:2], waypoints[0].position_enu_m[:2])
        self.assertEqual(min(p[2] for p in sim.scan.path), cfg.source[2])
        self.assertAlmostEqual(max(p[2] for p in sim.scan.path) - cfg.source[2], 1)
        for t in np.linspace(1, 5, 41):
            ray = sim.scan.world_ray(sim.scan.solve(*sim.scan.target(t)))
            distance = sim.scan.intersection(ray)[0]
            self.assertGreaterEqual((sim.scan.lidar + distance * ray)[2], cfg.source[2] - 1e-12)
        self.assertEqual(len(sim.scan.path), 5)

    def test_damp_replay_uses_logged_motion_from_the_measured_initial_pose(self):
        with TemporaryDirectory() as directory:
            out = Path(directory)
            (out / "logs").mkdir()
            events = [
                dict(event="start", frame=dict(pitch_sign=1, yaw_sign=-1)),
                dict(event="initial", state=dict(ra_degrees=0, dec_degrees=20)),
                dict(event="plan", began_monotonic_s=100, live_targets=False,
                     settings=vars(self.controller), segments=[(.3, (-20, 0), (10, 0), .3)]),
            ]
            (out / "logs/sweep.jsonl").write_text("\n".join(map(json.dumps, events)))
            (out / "mount-coordinates.jsonl").write_text(json.dumps(dict(
                started_monotonic_s=100.19, finished_monotonic_s=100.21, joint_offsets_deg=(0, 12),
            )) + "\n")
            sim = Simulation(recorded_experiment(out))
        self.assertAlmostEqual(sim.samples[0].actual_az_deg, -20)
        sim.advance()
        self.assertAlmostEqual(sim.samples[-1].actual_az_deg, -16)
        self.assertAlmostEqual(sim.samples[-1].target_az_deg, -10)

    def test_live_replay_preserves_issued_aim_measured_pose_and_wind_changes(self):
        with TemporaryDirectory() as directory:
            out = Path(directory)
            (out / "logs").mkdir()
            events = [
                dict(event="start", frame=dict(pitch_sign=1, yaw_sign=-1), wind_scan=dict(
                    outlet_range_m=2.7, far_m=5, wind_port="/dev/test",
                )),
                dict(event="initial", state=dict(ra_degrees=0, dec_degrees=20)),
                dict(event="plan", began_monotonic_s=100, live_targets=True,
                     settings=vars(self.controller), segments=[(.4, (-20, 0), (-20, 0), .4)]),
                dict(event="wind", received_monotonic_s=99.99, speed_m_s=2, wind_from_deg=270),
                dict(event="target", issued_at=100, commanded_azel=(10, 0)),
                dict(event="wind", received_monotonic_s=100.1, speed_m_s=1, wind_from_deg=180),
                dict(event="target", issued_at=100.1, commanded_azel=(3, 0)),
            ]
            (out / "logs/sweep.jsonl").write_text("\n".join(map(json.dumps, events)))
            (out / "mount-coordinates.jsonl").write_text(json.dumps(dict(
                started_monotonic_s=100.19, finished_monotonic_s=100.21, joint_offsets_deg=(0, 12),
            )))
            cfg = recorded_experiment(out)
        sim = Simulation(Experiment(**json.loads(json.dumps(asdict(cfg)))))
        self.assertEqual(cfg.mode, "downwind")
        self.assertAlmostEqual(sim.samples[0].actual_az_deg, -20)
        sim.advance()
        self.assertAlmostEqual(sim.samples[-1].actual_az_deg, -16)
        self.assertAlmostEqual(sim.samples[-1].target_az_deg, 3)
        sim.advance()
        np.testing.assert_allclose(sim.frame()["replay_wind_enu_m_s"], (0, 1, 0))

    def test_field_preview_uses_the_configured_traverse_height_above_the_outlet(self):
        motion = {
            "targets": [{"duration_s": 2}, {"duration_s": 5}],
            "wind_scan": {"outlet_range_m": 2.82, "far_m": 1, "wind_port": "/dev/test", "height_m": .5},
        }
        with patch("lidar_feedback.downwind.stream_thies_wind",
                   return_value=nullcontext(lambda: WindSample(monotonic(), WindReading(.6, 82)))):
            cfg = field_experiment(motion, self.controller, None)
        sim = Simulation(Experiment(**json.loads(json.dumps(asdict(cfg)))))
        for point in sim.scan.path:
            self.assertAlmostEqual(point[2] - cfg.source[2], .5)
        self.assertAlmostEqual(sim.scan.target(1)[1], math.degrees(math.atan2(.25, 2.82)))
        self.assertAlmostEqual(sim.scan.target(2)[1], math.degrees(math.atan2(.5, 2.82)))

    def test_calm_field_preview_holds_for_the_full_traverse(self):
        motion = {
            "targets": [{"duration_s": .35}],
            "wind_scan": {"outlet_range_m": 2.7, "far_m": 5, "wind_port": "/dev/test"},
        }
        with patch("lidar_feedback.downwind.stream_thies_wind",
                   return_value=nullcontext(lambda: WindSample(monotonic(), WindReading(0)))):
            cfg = field_experiment(motion, self.controller, None)
        sim = Simulation(cfg)
        while not sim.done:
            sim.advance()
        self.assertEqual(sim.mount_end, .35)
        self.assertEqual(sim.mount_state, "duration elapsed")
        np.testing.assert_array_equal([s.actual_az_deg for s in sim.samples], 0)
        np.testing.assert_array_equal([s.actual_el_deg for s in sim.samples], 0)


class PlumeTests(unittest.TestCase):
    def test_exact_3d_ejection_within_tick_and_mass_after_shutoff(self):
        cfg = Experiment(
            parcels=1,
            release_s=0.34,
            wind_enu_m_s=(1, -0.3, 0.4),
            outlet_velocity_enu_m_s=(-0.6, 2, 1),
            settling_m_s=0.15,
            diffusivity_m2_s=0,
            outlet_radius_m=0,
            entrainment_s=0.7,
        )
        plume = Plume(cfg)
        plume.advance(0, 0.1)
        self.assertEqual(plume.emitted, 0)
        plume.advance(0.1, 0.83)
        plume.advance(0.83, 2.34)
        age = 2.34 - 0.17
        wind = np.array([1, -0.3, 0.25])
        expected = (
            cfg.source
            + wind * age
            + (cfg.outlet_velocity_enu_m_s - wind) * 0.7 * (1 - math.exp(-age / 0.7))
        )
        np.testing.assert_allclose(plume.airborne[0], expected)
        self.assertEqual(plume.emitted, 1)
        self.assertAlmostEqual(plume.emitted * plume.mass_mg, cfg.release_s * cfg.mass_rate_mg_s)

    def test_seeded_diffusion_variance_and_deposition(self):
        cfg = Experiment(
            parcels=12000,
            height_m=50,
            release_s=1e-6,
            wind_enu_m_s=(0, 0, 0),
            outlet_velocity_enu_m_s=(0, 0, 0),
            outlet_radius_m=0,
            settling_m_s=0,
            diffusivity_m2_s=0.2,
        )
        a, b = Plume(cfg), Plume(cfg)
        for plume in (a, b):
            plume.advance(0, 2)
        np.testing.assert_array_equal(a.positions, b.positions)
        np.testing.assert_allclose(np.var(a.airborne, axis=0), 2 * 0.2 * 2, rtol=0.05)
        fall = Plume(
            Experiment(
                parcels=7,
                release_s=0.2,
                height_m=0.1,
                rows=1,
                outlet_radius_m=0,
                wind_enu_m_s=(0, 0, -1),
                outlet_velocity_enu_m_s=(0, 0, -1),
                diffusivity_m2_s=0,
            )
        )
        fall.advance(0, 1)
        self.assertEqual((fall.emitted, len(fall.airborne), fall.deposited), (7, 0, 7))

    def test_seeded_runs_independent_of_viewer_cadence_and_empty_release(self):
        cfg = Experiment(
            mode="csv", path_csv="az,el,duration\n0,0,.3", release_s=0.45, tail_s=0.35, parcels=20
        )
        a, b = Simulation(cfg), Simulation(cfg)
        while not a.done:
            a.advance()
            a.frame()
        while not b.done:
            b.advance()
        self.assertEqual(a.samples, b.samples)
        self.assertEqual(a.mount_state, "settled")
        self.assertGreaterEqual(a.t, cfg.release_s + cfg.tail_s)
        calm = Simulation(Experiment(wind_enu_m_s=(0, 0, 1), release_s=0, calm_bearing_deg=45))
        np.testing.assert_allclose(calm.scan.normal, [math.sqrt(0.5), math.sqrt(0.5), 0])
        self.assertEqual(calm.plume.emitted, 0)


class FollowingTests(unittest.TestCase):
    def test_achieved_initial_pose_hits_surveyed_outlet(self):
        cfg = Experiment(
            outlet_bearing_deg=38,
            baseline_azimuth_deg=12,
            baseline_elevation_deg=-8,
            baseline_roll_deg=23,
        )
        sim = Simulation(cfg)
        self.assertGreater(np.linalg.norm(sim.mount.joints), 10)
        self.assertEqual(sim.mount_state, "at outlet")
        np.testing.assert_allclose(sim.scan.lidar + cfg.separation_m * sim.ray, cfg.source, atol=1e-12)
        np.testing.assert_allclose(sim.goal_ray, sim.ray, atol=1e-12)
        np.testing.assert_array_equal(sim.mount.command, 0)
        np.testing.assert_array_equal(sim.frame()["section_center"], cfg.source)
        with self.assertRaisesRegex(ValueError, "outlet is outside"):
            Simulation(Experiment(baseline_azimuth_deg=180))

    def test_centroid_prediction_during_and_after_finite_release(self):
        cfg = Experiment(
            wind_enu_m_s=(2, -1, 0.4),
            outlet_velocity_enu_m_s=(-1, 0.5, 2),
            entrainment_s=0.6,
            settling_m_s=0.15,
            release_s=2.5,
        )
        track = PlumeTrack(cfg)
        drift = np.array([2, -1, 0.25])
        for t in (1e-8, 0.9, 2.5, 9.0):
            # Independent midpoint quadrature over all emitting times.
            ages = t - min(t, cfg.release_s) * (np.arange(2000)[:, None] + 0.5) / 2000
            expected = (
                cfg.source
                + drift * ages
                - (cfg.outlet_velocity_enu_m_s - drift)
                * cfg.entrainment_s
                * np.expm1(-ages / cfg.entrainment_s)
            )
            np.testing.assert_allclose(track.predict(t), expected.mean(axis=0), atol=3e-8)

    def test_only_gated_achieved_beam_ranges_update_position(self):
        cfg = Experiment(
            wind_enu_m_s=(0, 0, 0), outlet_velocity_enu_m_s=(0, 0, 0), settling_m_s=0, diffusivity_m2_s=0
        )
        sim = Simulation(cfg)
        track, ranges = sim.scan.track, sim.obs.ranges
        inside = np.argmin(abs(ranges - cfg.separation_m - 0.6))
        outside = np.argmin(abs(ranges - cfg.separation_m - 5))
        profile = np.zeros_like(ranges)
        profile[outside] = 100
        profile[inside] = cfg.track_threshold_mg_m3 / 2
        track.correct(1, PERIOD, sim.scan.lidar, sim.ray, ranges, profile)
        self.assertIsNone(track.return_range)
        profile[inside] = 1
        track.correct(1, PERIOD, sim.scan.lidar, sim.ray, ranges, profile)
        self.assertAlmostEqual(track.return_range, ranges[inside])
        magnitude = np.linalg.norm(track.bias)
        self.assertGreater(magnitude, 0)
        np.testing.assert_allclose(track.bias, sim.ray * magnitude, atol=1e-12)
        track.correct(1.1, PERIOD, sim.scan.lidar, -sim.ray, ranges, profile)
        self.assertIsNone(track.return_range)
        self.assertLess(np.linalg.norm(track.bias), magnitude)

    def test_beam_and_section_follow_released_cloud_through_tail(self):
        # The original slow-release benchmark is within the mount's slew envelope.
        cfg = Experiment(
            outlet_velocity_enu_m_s=(3, 0, 0.6), outlet_radius_m=0.08,
            mass_rate_mg_s=12, release_s=25, tail_s=10,
        )
        sim = Simulation(cfg)
        initial = sim.ray.copy()
        while not sim.done:
            sim.advance()
        self.assertAlmostEqual(sim.t, cfg.release_s + cfg.tail_s)
        self.assertEqual(sim.mount_state, "track complete")
        airborne = [s for s in sim.samples if s.airborne_mg > 0]
        misses = np.array([s.centroid_miss_m for s in airborne])
        self.assertLess(np.sqrt(np.mean(misses**2)), 1)
        self.assertGreater(sum(s.return_range_m is not None for s in airborne), 0.8 * len(airborne))
        self.assertGreater(
            sim.scan.center[0], sim.samples[round(cfg.release_s / PERIOD)].section_east_m + 10
        )
        centroid = sim.plume.airborne.mean(axis=0)
        offset = centroid - sim.scan.lidar
        self.assertAlmostEqual(misses[-1], np.linalg.norm(np.cross(offset, sim.ray)))
        self.assertLess(misses[-1], np.linalg.norm(np.cross(offset, initial)) / 10)
        distance, cross, up = sim.hit
        np.testing.assert_allclose(
            sim.scan.lidar + distance * sim.ray,
            sim.scan.center + cross * sim.scan.cross + [0, 0, up],
            atol=1e-10,
        )
        slab = sim.plume.airborne - sim.scan.center
        kept = (
            (abs(slab @ sim.scan.normal) <= cfg.slab_m / 2)
            & (abs(slab @ sim.scan.cross) <= sim.obs.x_edges[-1])
            & (abs(slab[:, 2]) <= sim.obs.z_edges[-1])
        )
        self.assertAlmostEqual(
            sim.obs.slab.sum() * sim.obs.cell_volume, np.count_nonzero(kept) * sim.plume.mass_mg
        )

    def test_missing_returns_rate_limits_and_unreachable_target(self):
        cfg = Experiment(
            separation_m=2,
            wind_enu_m_s=(20, 0, 0),
            outlet_velocity_enu_m_s=(20, 0, 0),
            settling_m_s=0,
            release_s=0.3,
            tail_s=0.7,
            track_threshold_mg_m3=1e10,
        )
        sim = Simulation(cfg)
        while not sim.done:
            sim.advance()
        self.assertIn("predicting", [s.mount_state for s in sim.samples])
        self.assertTrue(all(s.return_range_m is None for s in sim.samples))
        np.testing.assert_allclose(sim.scan.center, sim.scan.track.predict(sim.t))
        joints = np.array([[s.lower_deg, s.upper_deg] for s in sim.samples])
        self.assertLessEqual(np.max(abs(np.diff(joints, axis=0))), 3 * PERIOD + 1e-12)
        self.assertGreater(sim.samples[-1].centroid_miss_m, 10)
        crossing = Simulation(
            Experiment(
                separation_m=2,
                wind_enu_m_s=(0, -10, 0),
                outlet_velocity_enu_m_s=(0, -10, 0),
                settling_m_s=0,
                release_s=0.5,
                tail_s=1,
            )
        )
        while not crossing.done:
            crossing.advance()
        self.assertEqual(crossing.mount_state, "outside workspace")
        np.testing.assert_array_equal(crossing.mount.command, 0)

    def test_empty_release_holds_outlet(self):
        for cfg in (
            Experiment(release_s=0, tail_s=0.5),
            Experiment(mass_rate_mg_s=0, release_s=0.3, tail_s=0.3),
        ):
            sim = Simulation(cfg)
            initial = sim.ray.copy()
            while not sim.done:
                sim.advance()
                np.testing.assert_allclose(sim.ray, initial)
                np.testing.assert_array_equal(sim.scan.center, sim.scan.source)
                self.assertIsNone(sim.samples[-1].centroid_miss_m)
        colocated = Simulation(
            Experiment(
                separation_m=0,
                wind_enu_m_s=(0, 0, 0),
                outlet_velocity_enu_m_s=(0, 0, 0),
                settling_m_s=0,
                diffusivity_m2_s=0,
                outlet_radius_m=0,
            )
        )
        colocated.advance()
        np.testing.assert_array_equal(colocated.mount.command, 0)
        self.assertNotEqual(colocated.mount_state, "outside workspace")

    def test_reacquires_return_when_plume_reenters_mount_workspace(self):
        # The outlet jet initially carries the puff behind the mount. Wind turns it back.
        sim = Simulation(
            Experiment(
                separation_m=1,
                release_s=0.2,
                tail_s=5,
                wind_enu_m_s=(0, 3, 0),
                outlet_velocity_enu_m_s=(0, -12, 0),
                entrainment_s=0.8,
                diffusivity_m2_s=0.005,
                settling_m_s=0,
            )
        )
        while not sim.done:
            sim.advance()
        lost = [i for i, sample in enumerate(sim.samples) if sample.mount_state == "outside workspace"]
        self.assertTrue(lost)
        self.assertTrue(
            any(
                s.mount_state == "following" and s.return_range_m is not None
                for s in sim.samples[lost[-1] + 1 :]
            )
        )


class ObservationTests(unittest.TestCase):
    def test_same_plume_aliases_at_field_rate_and_resolves_at_one_mhz(self):
        ray = np.array([0.0, 1.0, 0.0])
        for rate, bins, expected in ((10_000_000, 125, 5.0103771), (1_000_000, 1200, 20.0)):
            with self.subTest(rate=rate):
                cfg = Experiment(pulse_rate_hz=rate)
                obs = Observation(cfg, Scan(cfg))
                lidar = obs.scan.lidar
                profile = obs.profile(np.array([lidar + 20 * ray]), 1.0, ray)
                self.assertEqual(len(profile), bins)
                self.assertLess(abs(obs.ranges[profile.argmax()] - expected), GATE_M / 2)
                # The same phase from a later pulse order contributes even beyond the saved window.
                far = lidar + (20 + 12 * cfg.unambiguous_range_m) * ray
                both = obs.profile(np.array([lidar + 20 * ray, far]), 1.0, ray)
                np.testing.assert_allclose(both, 2 * profile)
                value = obs.record_section(np.empty((0, 3)), 0, (20, 0, 0), PERIOD, profile)
                self.assertGreater(value, 0.9 * profile.max())

    def test_pulse_response_wraps_before_acquisition_crop(self):
        cfg = Experiment()
        scan = Scan(cfg)
        obs = Observation(cfg, scan)
        ray = np.array([0.0, 1.0, 0.0])
        point = np.array([scan.lidar + (cfg.unambiguous_range_m - GATE_M / 2) * ray])
        profile = obs.profile(point, 1.0, ray)
        self.assertGreater(profile[0], 0.8 * profile.max())
        self.assertAlmostEqual(float(profile.sum()) * GATE_M, 1 / (2 * math.pi * cfg.kernel_m**2), places=5)
        cropped = Observation(Experiment(range_bins=20), scan)
        np.testing.assert_array_equal(cropped.profile(point, 1.0, ray), profile[:20])
        self.assertIsNone(cropped.record_section(point, 1.0, (3, 0, 0), PERIOD, profile[:20]))

    def test_ground_intercepts_true_ray_before_range_folding(self):
        cfg = Experiment()
        scan = Scan(cfg)
        obs = Observation(cfg, scan)
        ray = np.array([0.0, math.sqrt(1 - 0.1**2), -0.1])  # Ground at 15 m.
        hidden = np.array([scan.lidar + 20 * ray])
        np.testing.assert_array_equal(obs.profile(hidden, 1.0, ray), 0)

    def test_tracker_uses_prediction_to_select_order_across_zero_delay(self):
        period = Experiment().unambiguous_range_m
        cfg = Experiment(
            separation_m=2 * period, wind_enu_m_s=(0, 0, 0),
            outlet_velocity_enu_m_s=(0, 0, 0), settling_m_s=0, diffusivity_m2_s=0,
        )
        sim = Simulation(cfg)
        profile = np.zeros_like(sim.obs.ranges)
        profile[[0, -1]] = [3, 1]
        track = sim.scan.track
        track.correct(1, PERIOD, sim.scan.lidar, sim.ray, sim.obs.ranges, profile)
        self.assertAlmostEqual(track.return_range, GATE_M / 4)
        self.assertGreater(track.bias @ sim.ray, 0)
        self.assertLess(np.linalg.norm(track.bias), GATE_M / 4)
        self.assertGreater(np.linalg.norm(track.position(1) - sim.scan.lidar), 2 * period)

    def test_unsupported_pulse_rate(self):
        with self.assertRaisesRegex(ValueError, "1 MHz or 10 MHz"):
            Experiment(pulse_rate_hz=200_000)

    def test_forward_gate_normalization_and_off_axis_rejection(self):
        cfg = Experiment(kernel_m=0.18)
        scan = Scan(cfg)
        obs = Observation(cfg, scan)
        ray = np.array([1.0, 0.0, 0.0])
        source = scan.lidar + [10, 0, 0]
        profile = obs.profile(np.array([source]), 2.0, ray)
        self.assertAlmostEqual(
            float(profile.sum()) * GATE_M, 2 / (2 * math.pi * cfg.kernel_m**2), places=5
        )
        self.assertLess(abs(obs.ranges[np.argmax(profile)] - 10), GATE_M / 2)
        off = obs.profile(np.array([source + [0, cfg.kernel_m, 0]]), 2.0, ray)
        np.testing.assert_allclose(off, profile * math.exp(-0.5), rtol=2e-7)
        np.testing.assert_array_equal(obs.profile(np.array([source]), 2.0, -ray), 0)

    def test_slab_excludes_off_plane_parcels_and_marks_no_forward_hit(self):
        cfg = Experiment()
        scan = Scan(cfg)
        obs = Observation(cfg, scan)
        positions = np.array([scan.center, scan.center + scan.normal * cfg.slab_m])
        _, value = obs.sample(positions, 0.8, scan.cross, None, PERIOD)
        self.assertAlmostEqual(obs.slab.sum() * obs.cell_volume, 0.8)
        np.testing.assert_array_equal(obs.sample_count, 0)
        self.assertIsNone(value)
