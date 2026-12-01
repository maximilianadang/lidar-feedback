"""Analytic range-filter checks and replay of a live estimator handoff."""

import csv
import importlib.util
import json
import unittest
from dataclasses import replace
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest.mock import patch

if importlib.util.find_spec("numpy") is None:
    raise unittest.SkipTest("Install the sim extra to run the estimator checks.")
import numpy as np

from lidar_feedback.simulator.config import Experiment
from lidar_feedback.simulator.model import Simulation
from lidar_feedback.simulator.tracking import TRACKERS, KalmanTrack


class EstimatorTests(unittest.TestCase):
    def setUp(self):
        self.cfg = Experiment(
            estimator="kalman", wind_enu_m_s=(0, 0, 0), outlet_velocity_enu_m_s=(0, 0, 0),
            settling_m_s=0, diffusivity_m2_s=0, separation_m=10,
        )
        self.lidar = np.array([0, 0, self.cfg.height_m])
        self.north = np.array([0, 1, 0])

    def test_scalar_range_update_and_dropout(self):
        track = KalmanTrack(self.cfg)
        dt = 0.1
        track.correct(dt, dt, self.lidar, self.north, np.array([10.4]), np.ones(1))
        prior = self.cfg.initial_sigma_m**2 + self.cfg.process_sigma_m_sqrt_s**2 * dt
        gain = prior / (prior + self.cfg.range_sigma_m**2)
        posterior = np.diag([prior, (1 - gain) * prior, prior])
        np.testing.assert_allclose(track.bias, 0.4 * gain * self.north)
        np.testing.assert_allclose(track.covariance, posterior)
        self.assertAlmostEqual(track.return_range, 10.4)
        track.correct(0.7, 0.6, self.lidar, self.north, np.array([10.4]), np.zeros(1))
        self.assertIsNone(track.return_range)
        np.testing.assert_allclose(track.bias, 0.4 * gain * self.north)
        np.testing.assert_allclose(track.covariance, posterior + np.eye(3) * self.cfg.process_sigma_m_sqrt_s**2 * 0.6)

    def test_changing_beam_matches_batch_linear_gaussian_solution(self):
        cfg = replace(self.cfg, process_sigma_m_sqrt_s=0)
        track = KalmanTrack(cfg)
        rays = np.asarray([self.north, [0.05, np.sqrt(1 - 0.05**2), 0]])
        offset = np.array([0.12, 0.24, 0])
        for tick, ray in enumerate(rays, start=1):
            distance = (np.asarray(cfg.source) + offset - self.lidar) @ ray
            track.correct(tick, 1, self.lidar, ray, np.array([distance]), np.ones(1))
            self.assertIsNotNone(track.return_range)
        information = np.eye(3) / cfg.initial_sigma_m**2 + rays.T @ rays / cfg.range_sigma_m**2
        expected = np.linalg.inv(information)
        np.testing.assert_allclose(track.covariance, expected, atol=1e-12)
        np.testing.assert_allclose(track.bias, expected @ rays.T @ (rays @ offset) / cfg.range_sigma_m**2)

    def test_pulse_wrap_innovation_and_ambiguous_order(self):
        period = self.cfg.unambiguous_range_m
        cfg = replace(self.cfg, separation_m=2 * period, process_sigma_m_sqrt_s=0)
        track = KalmanTrack(cfg)
        track.correct(1, 1, self.lidar, self.north, np.array([period - 0.1, 0.1]), np.array([1, 3]))
        self.assertAlmostEqual(track.return_range, 0.05)
        self.assertGreater(track.bias @ self.north, 0)
        for sigma in (0.01, 3.0):  # Statistically implausible residual, or ambiguous pulse order.
            track = KalmanTrack(replace(cfg, initial_sigma_m=sigma, range_sigma_m=0.02))
            track.correct(1, 1, self.lidar, self.north, np.array([0.5]), np.ones(1))
            self.assertIsNone(track.return_range)
            np.testing.assert_array_equal(track.bias, 0)
            np.testing.assert_array_equal(track.covariance, sigma**2 * np.eye(3))

    def test_validation_and_empty_release(self):
        for values in ({"range_sigma_m": 0}, {"process_sigma_m_sqrt_s": -1}, {"estimator": "typo"},
                       {"estimator_switches": [(2, "kalman"), (1, "fixed_gain")]},
                       {"estimator_switches": [(0, "typo")]},
                       {"mode": "raster", "estimator_switches": [(1, "kalman")]}):
            with self.subTest(values=values), self.assertRaises(ValueError):
                replace(self.cfg, **values)
        with self.assertRaisesRegex(ValueError, "final sample"):
            Simulation(replace(self.cfg, estimator_switches=[(120, "fixed_gain")]))
        empty = Simulation(replace(self.cfg, release_s=0, tail_s=0.2))
        empty.advance()
        self.assertIsNone(empty.frame()["centroid_sigma_enu_m"])
        self.assertIsNone(empty.samples[-1].return_range_m)

    def test_handoff_to_absolute_position_and_velocity_tracker(self):
        class LinearTrack:
            name, label = "linear", "Constant velocity"
            return_range = covariance = None

            def __init__(self, cfg):
                self.velocity = np.array([0.2, 0.1, 0.0])
                self.initialize_at(0, np.asarray(cfg.source))

            def initialize_at(self, t, position_enu_m):
                self.epoch = t
                self.origin = position_enu_m.copy()

            def position(self, t):
                return self.origin + (t - self.epoch) * self.velocity

            def correct(self, t, dt, lidar, ray, ranges, profile, *, threshold):
                pass  # A constant-velocity predictor for exercising the public tracker contract.

        with patch.dict(TRACKERS, {LinearTrack.name: LinearTrack}):
            cfg = replace(self.cfg, scan_policy="centroid_breadth",
                          estimator_switches=((2, "linear"), (4, "kalman")))
            sim = Simulation(cfg)
            sim.advance()
            sim.advance()
            incoming = sim.scan.track
            self.assertIsInstance(incoming, LinearTrack)
            self.assertEqual(incoming.epoch, sim.t)
            np.testing.assert_array_equal(incoming.origin, sim.scan.center)
            sim.advance()
            np.testing.assert_allclose(sim.scan.center, incoming.origin + 0.1 * incoming.velocity)
            self.assertGreater(sim.samples[-1].scheduled_crosswind_offset_m, 0)
            sim.advance()
            self.assertIsInstance(sim.scan.track, KalmanTrack)
            np.testing.assert_allclose(sim.scan.track.position(sim.t), incoming.position(sim.t))
            np.testing.assert_array_equal(sim.scan.track.covariance, np.eye(3) * cfg.initial_sigma_m**2)

    @unittest.skipUnless(importlib.util.find_spec("matplotlib"), "Archive test requires the sim extra.")
    def test_live_handoff_persists_and_replays(self):
        from lidar_feedback.simulator.server import Session

        with TemporaryDirectory() as temp:
            session = Session(replace(self.cfg, estimator="fixed_gain", release_s=0.6, tail_s=0.2), Path(temp))
            with self.assertRaises(ValueError):
                session.advance({"estimator": "kalman", "scan_policy": "unknown"})
            self.assertEqual(session.model.estimator_switches, [])
            session.advance({"estimator": "kalman", "scan_policy": "centroid_breadth"})
            before = session.advance({"tick": 2})
            session.advance({"estimator": "fixed_gain"})
            switched = session.advance({"estimator": "kalman"})
            session.advance({"estimator": "kalman"})  # A retry cannot reset the active filter.
            for key in ("tick", "sample", "section_center", "ray", "goal_ray", "profile", "particles"):
                self.assertEqual(before[key], switched[key])
            self.assertLess(before["centroid_sigma_enu_m"][1], self.cfg.initial_sigma_m)
            np.testing.assert_array_equal(switched["centroid_sigma_enu_m"], [self.cfg.initial_sigma_m] * 3)
            session.advance({"tick": 4})
            frame = session.advance({"estimator": "fixed_gain"})
            self.assertEqual(frame["active_estimator"], "fixed_gain")
            self.assertEqual(frame["sample"]["estimator"], "kalman")
            self.assertIsNone(frame["centroid_sigma_enu_m"])
            tracker = session.model.scan.track
            handoff = session.advance({"scan_policy": "centroid"})
            self.assertEqual(handoff["sample"], frame["sample"])
            self.assertEqual(handoff["active_scan_policy"], "centroid")
            self.assertIs(tracker, session.model.scan.track)
            session.advance({"scan_policy": "centroid"})
            session.advance({"finish": True})
            with self.assertRaisesRegex(ValueError, "finished"):
                session.advance({"estimator": "kalman"})
            config = json.loads((session.path / "config.json").read_text())
            self.assertEqual(config["scan_policy_switches"], [[0, "centroid_breadth"], [4, "centroid"]])
            self.assertEqual(config["estimator_switches"], [[0, "kalman"], [2, "fixed_gain"], [2, "kalman"], [4, "fixed_gain"]])
            replay = Simulation(Experiment(**config))
            while not replay.done:
                replay.advance()
            self.assertEqual(replay.samples, session.model.samples)
            np.testing.assert_array_equal(replay.profiles, session.model.profiles)
            with np.load(session.path / "fields.npz") as archive:
                np.testing.assert_array_equal(archive["centroid_covariance_enu_m2"], replay.covariances)
            with (session.path / "telemetry.csv").open() as stream:
                rows = list(csv.DictReader(stream))
            self.assertEqual([row["estimator"] for row in rows], [s.estimator for s in replay.samples])
            self.assertEqual(rows[0]["centroid_beam_sigma_m"], "")
            self.assertGreater(float(rows[1]["centroid_beam_sigma_m"]), 0)
