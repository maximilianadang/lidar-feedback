import math
import json
import unittest
from dataclasses import replace
from pathlib import Path
from tempfile import TemporaryDirectory

import numpy as np

from lidar_feedback.simulator.config import GATE_M, Experiment
from lidar_feedback.simulator.model import Simulation
from lidar_feedback.simulator.photon_counts import (
    AIR_EXTINCTION_M1, REFERENCE_PULSES, REFERENCE_RANGE_M, PhotonBudget, replay_photon_counts,
)


class PhotonCountTests(unittest.TestCase):
    def test_photon_feedback_controls_the_mount_without_consulting_ideal_concentration(self):
        cfg = Experiment(measurement_source="photons", outlet_bearing_deg=90,
                         estimator="kalman", scan_policy="centroid_breadth",
                         release_s=1.5, tail_s=0.5, photon_background_cps=0)
        def run(**settings):
            sim = Simulation(replace(cfg, **settings))
            while not sim.done:
                sim.advance()
            return sim

        dark, illuminated = run(photon_reference_counts=0), run()
        np.testing.assert_array_equal(illuminated.plume.positions, dark.plume.positions)
        self.assertGreater(np.max(dark.profiles), 0)
        np.testing.assert_array_equal(dark.sensor.receiver.arrays()[1], 0)
        self.assertTrue(all(s.return_range_m is None for s in dark.samples))
        self.assertTrue(any(s.return_range_m is not None for s in illuminated.samples))
        self.assertNotEqual(dark.samples[-1].actual_az_deg, illuminated.samples[-1].actual_az_deg)
        screened = run(photon_threshold_counts=1e8)
        self.assertGreater(np.max(screened.sensor.receiver.arrays()[1]), 0)
        self.assertTrue(all(s.return_range_m is None for s in screened.samples))
        self.assertTrue(all(s.crosswind_fwhm_m is None for s in screened.samples))

    def test_exposures_in_feedback_display_and_archive_are_the_same_draw(self):
        from lidar_feedback.simulator.results import save_run

        for rate in (1_000_000, 10_000_000):
            with self.subTest(rate=rate), TemporaryDirectory() as tmp:
                cfg = Experiment(measurement_source="photons", pulse_rate_hz=rate, photon_seed=[72, 4],
                                 outlet_bearing_deg=90, release_s=0.4, tail_s=0.2,
                                 estimator_switches=((2, "kalman"),))
                sim = Simulation(cfg)
                self.assertEqual(len(sim.sensor.receiver.counts), 0)
                while not sim.done:
                    sim.advance()
                    receiver = sim.sensor.receiver
                    np.testing.assert_array_equal(sim.frame()["profile"], receiver.counts[-1])
                    np.testing.assert_array_equal(sim.reading.weights, np.maximum(receiver.counts[-1] - receiver.background, 0))
                folder = save_run(sim, Path(tmp) / "run")
                with np.load(folder / "fields.npz") as archive:
                    dust, raw = receiver.arrays()
                    np.testing.assert_array_equal(archive["raw_counts"], raw)
                    np.testing.assert_array_equal(archive["expected_dust_counts"], dust)
                    np.testing.assert_array_equal(archive["photon_exposure_edges_s"], [s.time_s for s in sim.samples])
                    self.assertEqual(len(raw) + 1, len(archive["profile_mg_m3"]))
                    predicted = np.random.default_rng(cfg.photon_seed).poisson(dust + archive["background_counts_per_bin"])
                    np.testing.assert_array_equal(raw, predicted)
                replay = Simulation(Experiment(**json.loads((folder / "config.json").read_text())))
                while not replay.done:
                    replay.advance()
                self.assertEqual(replay.samples, sim.samples)
                np.testing.assert_array_equal(replay.sensor.receiver.arrays()[1], raw)

    def test_photon_configuration_and_empty_exposure_history(self):
        for settings in ({"measurement_source": "unknown"}, {"photon_threshold_counts": 0},
                         {"photon_seed": [-1]}, {"photon_seed": []}, {"photon_background_cps": -1}):
            with self.subTest(settings=settings), self.assertRaises(ValueError):
                Experiment(**settings)
        cfg = Experiment(measurement_source="photons", release_s=0, tail_s=0)
        sim = Simulation(cfg)
        self.assertTrue(sim.done)
        expected, counts = sim.sensor.receiver.arrays()
        self.assertEqual(expected.shape, (0, len(sim.obs.ranges)))
        self.assertEqual(counts.shape, expected.shape)

    def test_optical_width_controls_both_echoes_and_the_centroid_gate(self):
        for width_ns in (1.5, 3.5, 6.0):
            with self.subTest(width_ns=width_ns):
                cfg = Experiment(pulse_width_ns=width_ns, kernel_m=0.001)
                sim = Simulation(cfg)
                obs = sim.obs
                gate = 60
                point = np.array([sim.scan.lidar + obs.ranges[gate] * sim.ray])
                concentration = obs.profile(point, 1.0, sim.ray)
                photons = PhotonBudget().signal_per_pulse(obs, point, 1.0, sim.ray)
                sigma = 299_792_458 * width_ns * 1e-9 / (2 * math.sqrt(8 * math.log(2)))
                for row, spread in ((photons, sigma), (concentration, math.hypot(sigma, cfg.kernel_m))):
                    expected_ratio = math.exp(-0.5 * (GATE_M / spread) ** 2)
                    self.assertAlmostEqual(row[gate + 1] / row[gate], expected_ratio, places=6)

                measurement = sim.scan.track._range_measurement(
                    0, sim.scan.lidar, sim.ray, obs.ranges, np.ones_like(obs.ranges)
                )
                expected_window = 3 * math.hypot(sigma, cfg.kernel_m, cfg.outlet_radius_m / 2)
                self.assertAlmostEqual(measurement.window_m, expected_window)

    def test_pulse_width_defaults_and_validation(self):
        self.assertEqual(Experiment().pulse_width_ns, 3.5)
        for width in (0, -1, float("nan"), float("inf")):
            with self.subTest(width=width), self.assertRaisesRegex(ValueError, "pulse_width_ns"):
                Experiment(pulse_width_ns=width)

    def test_broad_pulse_spreads_one_return_over_the_full_period_before_cropping(self):
        for rate in (1_000_000, 10_000_000):
            with self.subTest(rate=rate):
                obs = Simulation(Experiment(pulse_rate_hz=rate, pulse_width_ns=8_000)).obs
                impulse = np.zeros(obs.period_bins)
                impulse[-1] = 1
                expected = np.full(len(obs.ranges), 1 / obs.period_bins)
                np.testing.assert_allclose(obs.blur_and_crop(impulse, obs.pulse_response), expected)

    def test_inverse_square_and_extinction_before_pulse_order_folding(self):
        sim = Simulation(Experiment(kernel_m=0.001))
        obs = sim.obs
        budget = PhotonBudget()
        density = 100.0
        # Put identical on-axis isolated dust layers in the last gate of two
        # consecutive pulse orders; transverse kernel gives exactly this density.
        mass_mg = density * 2 * math.pi * sim.cfg.kernel_m**2 * GATE_M
        r1 = obs.ranges[-1]
        r2 = r1 + sim.cfg.unambiguous_range_m
        near, far = [sim.scan.lidar + r * sim.ray for r in (r1, r2)]

        def signal(*positions):
            return budget.signal_per_pulse(obs, np.array(positions), mass_mg, sim.ray)

        a, b = signal(near), signal(far)
        dust_depth = budget.mass_extinction_m2_kg * 1e-6 * density * GATE_M
        bin_depth = dust_depth + AIR_EXTINCTION_M1 * GATE_M
        gate_attenuation = -math.expm1(-2 * bin_depth) / (2 * bin_depth)
        expected = (budget.reference_counts / REFERENCE_PULSES * density * (REFERENCE_RANGE_M / r1) ** 2
                    * math.exp(-2 * AIR_EXTINCTION_M1 * (r1 - GATE_M / 2)) * gate_attenuation)
        self.assertAlmostEqual(a.sum(), expected, places=15)
        np.testing.assert_allclose(b, a * (r1 / r2) ** 2 * math.exp(-2 * AIR_EXTINCTION_M1 * (r2 - r1)))
        np.testing.assert_allclose(signal(near, far), a + b * math.exp(-2 * dust_depth))
        self.assertGreater(a[0], 0)  # optical pulse wraps from the last bin into the first

    def test_empty_beam_and_full_exposure_noise_at_both_pulse_rates(self):
        budget = PhotonBudget()
        for prf, gates, background in ((10_000_000, 125, 5.0), (1_000_000, 1200, 0.5)):
            with self.subTest(prf=prf):
                sim = Simulation(Experiment(release_s=0, tail_s=0.2, pulse_rate_hz=prf))
                dust, counts = replay_photon_counts(sim, budget, np.random.default_rng(32))
                np.testing.assert_array_equal(dust, np.zeros((2, gates)))
                expected = np.random.default_rng(32).poisson(np.full((2, gates), background))
                np.testing.assert_array_equal(counts, expected)
