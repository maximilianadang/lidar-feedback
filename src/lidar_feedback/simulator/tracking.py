"""Plume-center prediction and range updates from a single achieved beam."""

import math
from typing import NamedTuple, Protocol

import numpy as np


class RangeReturn(NamedTuple):
    residual_m: float
    apparent_m: float
    window_m: float


class CentroidTracker(Protocol):
    """The state shared with pointing, telemetry and an incoming estimator is in ENU meters."""

    name: str
    label: str
    covariance: np.ndarray | None
    return_range: float | None

    def position(self, t: float) -> np.ndarray: ...
    def initialize_at(self, t: float, position_enu_m: np.ndarray) -> None: ...
    def correct(self, t, dt, lidar, ray, ranges, profile, *, threshold: float) -> None: ...


class _TransportTrack:
    covariance = None  # Only probabilistic estimators supply a centroid covariance.

    def __init__(self, cfg):
        self.cfg = cfg
        self.source = np.asarray(cfg.source)
        self.drift = np.asarray(cfg.transport_velocity)
        self.exit_excess = np.asarray(cfg.outlet_velocity_enu_m_s) - self.drift
        self.bias = np.zeros(3)
        self.return_range = None
        self.has_release = cfg.has_release

    def predict(self, t):
        """Mean free-flight position over the uniform distribution of emitted parcel ages."""
        if t <= 0 or not self.has_release:
            return self.source.copy()
        width = min(t, self.cfg.release_s)
        youngest = t - width
        age = youngest + width / 2
        tau = self.cfg.entrainment_s
        # Mean of exp(-age/tau) for ages between youngest and t. Use the
        # series near zero to preserve the initial outlet-velocity displacement.
        x = width / tau
        mean_loss = x * (0.5 - x / 6) if x < 1e-5 else 1 + math.expm1(-x) / x
        memory = -math.expm1(-youngest / tau) + math.exp(-youngest / tau) * mean_loss
        return self.source + self.drift * age + self.exit_excess * (tau * memory)

    def position(self, t):
        center = self.predict(t) + self.bias
        center[2] = max(0.0, center[2])
        return center

    def initialize_at(self, t, position_enu_m):
        self.bias = position_enu_m - self.predict(t)

    def correct(self, t, dt, lidar, ray, ranges, profile, *, threshold=None):
        self.return_range = None
        if dt <= 0 or not self.has_release:
            return
        measurement = self._range_measurement(t, lidar, ray, ranges, profile, threshold=threshold)
        if self._update(dt, ray, measurement):
            self.return_range = measurement.apparent_m

    def _range_measurement(self, t, lidar, ray, ranges, profile, *, threshold=None):
        """Extract one centroid-range proxy from the profile on the achieved ray."""
        if threshold is None:
            threshold = self.cfg.track_threshold_mg_m3
        offset = self.position(t) - lidar
        distance = float(offset @ ray)
        mean_age = t - min(t, self.cfg.release_s) / 2
        window = 3 * math.hypot(
            self.cfg.kernel_m, self.cfg.outlet_radius_m / 2, self.cfg.pulse_sigma_m,
            math.sqrt(2 * self.cfg.diffusivity_m2_s * mean_age),
        )
        period = self.cfg.unambiguous_range_m
        if distance > 0 and window < period / 2 and np.linalg.norm(offset - distance * ray) <= window:
            # Each delay has multiple possible ranges. Select the pulse order nearest the prediction.
            residual = (ranges - distance + period / 2) % period - period / 2
            gates = (
                (np.abs(residual) <= window)
                & (distance + residual >= 0)
                & (profile >= threshold)
            )
            if np.any(gates):
                correction = float(np.average(residual[gates], weights=profile[gates]))
                return RangeReturn(correction, (distance + correction) % period, window)
        return None


class PlumeTrack(_TransportTrack):
    """Fixed-gain radial observer used in the original simulator."""

    name = "fixed_gain"
    label = "Fixed-gain observer"

    def _update(self, dt, ray, measurement):
        if measurement is None:
            self.bias *= math.exp(-dt / 2.0)
            return False
        gain = -math.expm1(-dt / 1.0)
        self.bias += gain * measurement.residual_m * ray
        self.bias *= min(1.0, measurement.window_m / max(np.linalg.norm(self.bias), 1e-12))
        return True


class KalmanTrack(_TransportTrack):
    """ENU centroid offset from nominal transport, with an isotropic random-walk prior."""

    name = "kalman"
    label = "Kalman filter"

    def __init__(self, cfg):
        super().__init__(cfg)
        self.covariance = np.eye(3) * cfg.initial_sigma_m**2

    def _update(self, dt, ray, measurement):
        prior = self.covariance + np.eye(3) * (self.cfg.process_sigma_m_sqrt_s**2 * dt)
        self.covariance = prior
        if measurement is None:
            return False
        projected = prior @ ray
        range_variance = self.cfg.range_sigma_m**2
        innovation_variance = float(ray @ projected) + range_variance
        limit = 3 * math.sqrt(innovation_variance)
        if limit >= self.cfg.unambiguous_range_m / 2 or abs(measurement.residual_m) > limit:
            return False
        gain = projected / innovation_variance
        self.bias += gain * measurement.residual_m
        # Joseph form keeps the covariance positive semidefinite through repeated range updates.
        residual_map = np.eye(3) - np.outer(gain, ray)
        posterior = residual_map @ prior @ residual_map.T + range_variance * np.outer(gain, gain)
        self.covariance = (posterior + posterior.T) / 2
        return True


TRACKERS: dict[str, type[CentroidTracker]] = {cls.name: cls for cls in (PlumeTrack, KalmanTrack)}


def make_tracker(cfg, name) -> CentroidTracker:
    if name not in TRACKERS:
        raise ValueError(f"Unknown plume estimator: {name!r}.")
    return TRACKERS[name](cfg)
