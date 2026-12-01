"""Check the crosswind observation geometry, scan commands, and width observability."""

import importlib.util
import math
import unittest
from dataclasses import replace

if importlib.util.find_spec("numpy") is None:
    raise unittest.SkipTest("Install the sim extra to run the scan policy checks.")
import numpy as np

from lidar_feedback.simulator.breadth import _fwhm
from lidar_feedback.simulator.config import Experiment
from lidar_feedback.simulator.model import Simulation
from lidar_feedback.simulator.mount import SPEED_LIMIT


class ScanPolicyTests(unittest.TestCase):
    def test_analytic_width_across_pulse_wrap_and_stale_looks(self):
        period = Experiment().unambiguous_range_m
        sim = Simulation(Experiment(separation_m=2 * period, wind_enu_m_s=(1, 0, 0)))
        delta = (sim.obs.ranges + period / 2) % period - period / 2
        sigma = 0.55
        profile = 5 * np.exp(-0.5 * (delta / sigma)**2)
        width, coverage = sim.transect.observe(0.1, sim.ray, profile)
        self.assertAlmostEqual(width, 2 * math.sqrt(2 * math.log(2)) * sigma, delta=0.1)
        self.assertGreater(coverage, 0.95)
        width, coverage = sim.transect.observe(0.2 + sim.cfg.flank_period_s / 2, -sim.ray, profile)
        self.assertIsNone(width)
        self.assertEqual(coverage, 0)

    def test_missing_gates_and_one_sided_looks_cannot_supply_a_width(self):
        x = np.arange(-3.0, 4.0)
        signal = np.array([0, 1, 3, 4, 3, 1, 0.0])
        self.assertAlmostEqual(_fwhm(x, signal, 0.02), 3.0)
        for index in (2, 4):
            missing = signal.copy()
            missing[index] = np.nan
            self.assertIsNone(_fwhm(x, missing, 0.02))
        self.assertIsNone(_fwhm(x, signal * 0.001, 0.02))
        self.assertIsNone(_fwhm(x + 5, signal, 0.02))
        period = Experiment().unambiguous_range_m
        for cfg in (Experiment(separation_m=2 * period, range_bins=10, wind_enu_m_s=(1,0,0)),
                    Experiment(separation_m=2 * period, width_m=30, wind_enu_m_s=(1,0,0))):
            sim = Simulation(cfg)
            width, _ = sim.transect.observe(1, sim.ray, np.ones_like(sim.obs.ranges))
            self.assertIsNone(width)

    def test_both_estimators_follow_both_policies_with_the_same_mount(self):
        base = Experiment(outlet_bearing_deg=90, outlet_velocity_enu_m_s=(0.4, 0, 0),
                          wind_enu_m_s=(0.4, 0, 0), release_s=8, tail_s=8)
        for estimator in ("fixed_gain", "kalman"):
            estimates = {}
            for policy in ("centroid", "centroid_breadth"):
                sim = Simulation(replace(base, estimator=estimator, scan_policy=policy))
                np.testing.assert_allclose(sim.ray, sim.goal_ray)
                while not sim.done:
                    sim.advance()
                samples = sim.samples
                self.assertTrue(all(s.scan_policy == policy and s.estimator == estimator for s in samples))
                angles = np.array([(s.lower_deg, s.upper_deg) for s in samples])
                self.assertLessEqual(np.abs(np.diff(angles, axis=0)).max(), SPEED_LIMIT * 0.1 + 1e-10)
                offsets = np.array([s.scheduled_crosswind_offset_m for s in samples])
                if policy == "centroid_breadth":
                    self.assertAlmostEqual(offsets.min(), -base.flank_span_m / 2)
                    self.assertAlmostEqual(offsets.max(), base.flank_span_m / 2)
                else:
                    np.testing.assert_array_equal(offsets, 0)
                estimates[policy] = sum(s.crosswind_fwhm_m is not None for s in samples)
            self.assertGreater(estimates["centroid_breadth"], estimates["centroid"])

    def test_policy_validation_and_empty_release(self):
        for params in ({"scan_policy": "typo"}, {"flank_span_m": 0}, {"flank_period_s": -1},
                       {"mode": "raster", "scan_policy": "centroid_breadth"},
                       {"scan_policy_switches": [(1, "typo")]}):
            with self.subTest(params=params), self.assertRaises(ValueError):
                Experiment(**params)
        sim = Simulation(Experiment(scan_policy="centroid_breadth", release_s=0, tail_s=0.3))
        while not sim.done:
            sim.advance()
        self.assertTrue(all(s.scheduled_crosswind_offset_m == 0 and s.crosswind_fwhm_m is None
                            for s in sim.samples))
        np.testing.assert_allclose(sim.ray, sim.goal_ray)
