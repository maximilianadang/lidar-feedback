"""Crosswind width from range profiles collected through a moving, center-height slice."""

import numpy as np


def _fwhm(x, values, threshold):
    """Full width at half maximum of a peak bracketed by contiguous observations."""
    observed = np.isfinite(values)
    if not observed.any():
        return None
    peak = int(np.nanargmax(values))
    half = float(values[peak]) / 2
    if half < threshold:
        return None
    # Stop at the first gap. Missing looks cannot be used as zero concentration.
    below_or_missing = ~observed | (values <= half)
    left = np.flatnonzero(below_or_missing[:peak])
    right = np.flatnonzero(below_or_missing[peak + 1:])
    if not left.size or not right.size:
        return None
    i, j = left[-1], peak + 1 + right[0]
    if not (observed[i] and observed[j] and x[i] < 0 < x[j]):
        return None
    lo = np.interp(half, [values[i], values[i + 1]], [x[i], x[i + 1]])
    hi = np.interp(half, [values[j], values[j - 1]], [x[j], x[j - 1]])
    return float(hi - lo)


class CrosswindTransect:
    def __init__(self, obs):
        self.cfg = obs.cfg
        self.scan = obs.scan
        self.ranges = obs.ranges
        self.edges = obs.x_edges
        self.x = (self.edges[:-1] + self.edges[1:]) / 2
        self.signal = np.zeros_like(self.x)
        self.seen = np.full_like(self.x, -np.inf)

    def recent(self, t):
        return t - self.seen <= self.cfg.flank_period_s / 2 + 1e-9

    def reset(self):
        self.seen.fill(-np.inf)

    def observe(self, t, ray, profile, *, threshold=None):
        """Register achieved range bins relative to the current estimated center."""
        cfg, scan = self.cfg, self.scan
        center = scan.center - scan.lidar
        projected = float(center @ ray)
        half_slab = cfg.slab_m / 2
        # Bound the allowed pulse orders by projecting the rectangular slice onto the ray.
        reach = (self.edges[-1] * abs(ray @ scan.cross) + half_slab * abs(ray @ scan.normal)
                 + cfg.kernel_m * abs(ray[2]))
        period = cfg.unambiguous_range_m
        if reach < period / 2:
            residual = (self.ranges - projected + period / 2) % period - period / 2
            distance = projected + residual
            gates = np.flatnonzero((abs(residual) <= reach) & (distance >= 0))
            offsets = distance[gates, None] * ray - center
            x = offsets @ scan.cross
            inside = ((abs(offsets @ scan.normal) <= half_slab) & (abs(offsets[:, 2]) <= cfg.kernel_m)
                      & (offsets[:, 2] + scan.center[2] >= 0) & (x >= self.edges[0]) & (x < self.edges[-1]))
            bins = np.searchsorted(self.edges, x[inside], side="right") - 1
            counts = np.bincount(bins, minlength=self.x.size)
            hit = counts > 0
            sums = np.bincount(bins, weights=profile[gates[inside]], minlength=self.x.size)
            self.signal[hit] = sums[hit] / counts[hit]
            self.seen[hit] = t
        fresh = self.recent(t)
        values = np.where(fresh, self.signal, np.nan)
        if threshold is None:
            threshold = cfg.track_threshold_mg_m3
        return _fwhm(self.x, values, threshold), float(fresh.mean())

    def reference_width(self, airborne, centroid, parcel_mass):
        """Independent particle-density transect through the true centroid, for scoring only."""
        sigma = self.cfg.kernel_m
        offsets = airborne - centroid
        radial_sq = (offsets @ self.scan.normal)**2 + offsets[:, 2]**2
        near = radial_sq <= (4 * sigma)**2
        x = offsets[near] @ self.scan.cross
        weights = np.exp(-0.5 * radial_sq[near] / sigma**2)
        scale = parcel_mass / ((2 * np.pi)**1.5 * sigma**3)
        density = np.exp(-0.5 * ((self.x[:, None] - x) / sigma)**2) @ weights * scale
        return _fwhm(self.x, density, self.cfg.track_threshold_mg_m3)
