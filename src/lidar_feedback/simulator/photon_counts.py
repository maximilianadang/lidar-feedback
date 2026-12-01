"""Low-flux photon returns and detector exposures along the achieved beam."""

import math
from dataclasses import dataclass

import numpy as np

from .config import GATE_M, LIGHT_M_S, PERIOD, Experiment
from .observation import gaussian_range_kernel


REFERENCE_RANGE_M = 15.0
REFERENCE_PULSES = 1_000_000
# Adrian's Earth V7 silica assumption: 380 nm spheres at 520 nm,
# Qext = 1.92464, density = 2000 kg/m³, kappa = 3 Qext / (2 rho d).
SILICA_EXTINCTION_M2_KG = Experiment.photon_mass_extinction_m2_kg
AIR_EXTINCTION_M1 = 3.912 / 111041


@dataclass(frozen=True)
class PhotonBudget:
    """Effective optically thin gain and stationary sky + dark background.

    reference_counts is the expected excess in one 800 ps bin at 15 m for
    1 mg/m³ and one million pulses. It includes pulse energy, aperture,
    throughput, detection efficiency and mass-specific backscatter.
    """

    reference_counts: float = Experiment.photon_reference_counts
    background_cps: float = Experiment.photon_background_cps
    mass_extinction_m2_kg: float = SILICA_EXTINCTION_M2_KG

    def __post_init__(self):
        for value in (self.reference_counts, self.background_cps, self.mass_extinction_m2_kg):
            if not math.isfinite(value) or value < 0:
                raise ValueError("Photon gain, background rate and mass extinction must be finite and nonnegative.")

    def background(self, pulses):
        return self.background_cps * pulses * (2 * GATE_M / LIGHT_M_S)

    @classmethod
    def from_config(cls, cfg):
        return cls(cfg.photon_reference_counts, cfg.photon_background_cps, cfg.photon_mass_extinction_m2_kg)

    def signal_per_pulse(self, obs, positions, mass_mg, ray):
        along, weights = obs.weighted_parcel_ranges(positions, mass_mg, ray)
        if not len(along):
            return np.zeros_like(obs.ranges)

        # Reconstruct mass density in true range. The far Gaussian tail can
        # extend beyond the last parcel. The laser pulse broadens the echo later.
        gates = (along / GATE_M).astype(int)
        kernel = gaussian_range_kernel(obs.cfg.kernel_m)
        first = max(0, int(gates.min()) - len(kernel) // 2)
        mass_histogram = np.bincount(gates - first, weights=weights)
        density = np.convolve(mass_histogram, kernel, mode="full")[len(kernel) // 2:]
        true_bins = first + np.arange(len(density))
        distance = (true_bins + 0.5) * GATE_M
        if ray[2] < 0:
            density[distance > -obs.cfg.height_m / ray[2]] = 0

        # One-way optical depth by bin. Integrate two-way transmission through
        # each uniform bin, including extinction on the path to its near edge.
        depth = (AIR_EXTINCTION_M1 + self.mass_extinction_m2_kg * 1e-6 * density) * GATE_M
        front_depth = AIR_EXTINCTION_M1 * first * GATE_M + np.cumsum(depth) - depth
        front_transmission = np.exp(-2 * front_depth)
        mean_transmission = front_transmission * (-np.expm1(-2 * depth) / (2 * depth))
        signal = (self.reference_counts / REFERENCE_PULSES * density
                  * (REFERENCE_RANGE_M / distance) ** 2 * mean_transmission)

        # Received photons from all pulse orders share a T2 phase histogram.
        # Both the range loss and the optical depth above use physical distance.
        phase_bins = true_bins % obs.period_bins
        folded = np.bincount(phase_bins, weights=signal, minlength=obs.period_bins)
        return obs.blur_and_crop(folded, obs.pulse_response)


class PhotonReceiver:
    """Integrate successive beam samples. Each completed exposure makes exactly one Poisson draw."""

    def __init__(self, obs, budget, rng):
        self.obs = obs
        self.budget = budget
        self.rng = rng
        self.previous = None
        self.background = 0.0
        self.dust = []
        self.counts = []

    def expose(self, positions, mass, ray, dt):
        current = self.budget.signal_per_pulse(self.obs, positions, mass, ray)
        previous, self.previous = self.previous, current
        if dt == 0:
            return np.zeros(current.shape, dtype=np.int64)
        if previous is None:
            raise ValueError("Sample the initial beam before the first photon exposure.")
        pulses = self.obs.cfg.pulse_rate_hz * dt
        expected = 0.5 * pulses * (previous + current)
        self.background = self.budget.background(pulses)
        raw = self.rng.poisson(expected + self.background)
        self.dust.append(expected)
        self.counts.append(raw)
        return raw

    def arrays(self):
        gates = len(self.obs.ranges)
        return (np.asarray(self.dust, dtype=float).reshape(-1, gates),
                np.asarray(self.counts, dtype=np.int64).reshape(-1, gates))


def replay_photon_counts(sim, budget, rng):
    """Observe the remaining trajectory with an independent detector, starting at the current tick."""
    receiver = PhotonReceiver(sim.obs, budget, rng)
    receiver.expose(sim.plume.airborne, sim.plume.mass_mg, sim.ray, 0)
    while not sim.done:
        sim.advance()
        receiver.expose(sim.plume.airborne, sim.plume.mass_mg, sim.ray, PERIOD)
    return receiver.arrays()
