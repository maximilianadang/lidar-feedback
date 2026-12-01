"""Independent slab truth and range-resolved measurements along the achieved ray."""

import math

import numpy as np

from .config import GATE_M


def gaussian_range_kernel(sigma_m, period_bins=None):
    if sigma_m < GATE_M / 40:  # Adjacent gates have zero weight at float64 precision.
        return np.ones(1)
    if period_bins is not None and sigma_m >= 2 * period_bins * GATE_M:
        # The first harmonic of this wrapped Gaussian is already below float64 precision.
        return np.full(period_bins, 1 / period_bins)
    half = math.ceil(4 * sigma_m / GATE_M)
    weights = np.exp(-0.5 * (np.arange(-half, half + 1) * GATE_M / sigma_m) ** 2)
    return weights / weights.sum()


class Observation:
    def __init__(self, cfg, scan):
        self.cfg = cfg
        self.scan = scan
        self.period_bins = round(cfg.unambiguous_range_m / GATE_M)
        self.ranges = (np.arange(min(cfg.range_bins, self.period_bins)) + 0.5) * GATE_M
        self.recorded_range_m = len(self.ranges) * GATE_M
        self.x_edges = np.linspace(-0.65 * cfg.width_m, 0.65 * cfg.width_m, 49)
        self.z_edges = np.linspace(
            -0.85 * cfg.height_span_m if scan.track else -min(scan.center[2], 0.85 * cfg.height_span_m),
            0.85 * cfg.height_span_m,
            37,
        )
        self.shape = (len(self.z_edges) - 1, len(self.x_edges) - 1)
        self.cell_volume = (
            (self.x_edges[1] - self.x_edges[0]) * (self.z_edges[1] - self.z_edges[0]) * cfg.slab_m
        )
        self.truth_integral = np.zeros(self.shape)
        self.sample_sum = np.zeros(self.shape)
        self.sample_count = np.zeros(self.shape, dtype=int)
        self.slab = np.zeros(self.shape)
        self.pulse_response = gaussian_range_kernel(cfg.pulse_sigma_m, self.period_bins)
        sigma = math.hypot(cfg.kernel_m, cfg.pulse_sigma_m)
        self.response = gaussian_range_kernel(sigma, self.period_bins)

    def weighted_parcel_ranges(self, positions, mass, ray):
        """True ranges and per-bin mass concentrations before longitudinal smoothing."""
        offset = positions - self.scan.lidar
        along = offset @ ray
        active = along >= 0
        if ray[2] < 0:
            active &= along <= -self.cfg.height_m / ray[2]
        # Orthogonal distance avoids cancellation when the instrument is far away.
        radial = offset[active] - along[active, None] * ray
        r2 = np.einsum("ij,ij->i", radial, radial)
        sigma2 = self.cfg.kernel_m**2
        weights = mass * np.exp(-0.5 * r2 / sigma2) / (2 * math.pi * sigma2 * GATE_M)
        return along[active], weights

    def profile(self, positions, mass, ray):
        along, weights = self.weighted_parcel_ranges(positions, mass, ray)
        # T2 references the latest SYNC. Superpose all pulse orders before cropping the acquisition.
        apparent = along % self.cfg.unambiguous_range_m
        gates = np.minimum((apparent / GATE_M).astype(int), self.period_bins - 1)
        histogram = np.bincount(gates, weights=weights, minlength=self.period_bins)
        return self.blur_and_crop(histogram, self.response).astype(np.float32)

    def blur_and_crop(self, histogram, response):
        """Convolve on the full pulse period, then select the recorded gates."""
        half = len(response) // 2
        padded = np.pad(histogram, (half, len(response) - 1 - half), mode="wrap")
        return np.convolve(padded, response, mode="valid")[:len(self.ranges)]

    def sample(self, positions, mass, ray, hit, dt):
        profile = self.profile(positions, mass, ray)
        return profile, self.record_section(positions, mass, hit, dt, profile)

    def record_section(self, positions, mass, hit, dt, profile):
        offsets = positions - self.scan.center
        slab = offsets[np.abs(offsets @ self.scan.normal) <= self.cfg.slab_m / 2]
        counts, _, _ = np.histogram2d(slab[:, 2], slab @ self.scan.cross, (self.z_edges, self.x_edges))
        self.slab = counts * (mass / self.cell_volume)
        self.truth_integral += self.slab * dt
        value = None
        if hit is not None and hit[2] >= -self.scan.center[2]:
            distance, x, z = hit
            apparent = distance % self.cfg.unambiguous_range_m
            if apparent >= self.recorded_range_m:
                return None
            period = self.cfg.unambiguous_range_m if len(self.ranges) == self.period_bins else None
            value = float(np.interp(apparent, self.ranges, profile, period=period))
            if (
                dt > 0
                and self.x_edges[0] <= x <= self.x_edges[-1]
                and self.z_edges[0] <= z <= self.z_edges[-1]
            ):
                ix = min(self.shape[1] - 1, np.searchsorted(self.x_edges, x, side="right") - 1)
                iz = min(self.shape[0] - 1, np.searchsorted(self.z_edges, z, side="right") - 1)
                self.sample_sum[iz, ix] += value
                self.sample_count[iz, ix] += 1
        return value
