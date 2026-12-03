"""A near-to-far scan that follows the live wind bearing at the outlet."""

from __future__ import annotations

import math
from contextlib import contextmanager
from dataclasses import dataclass
from pathlib import Path
from time import monotonic

from .scan import (
    Vector, WindReading, _finite, _in_forward_half, _interpolate_position, _outlet_height_start,
    _pointing, _scan_direction, _site_geometry, _validate_site,
)
from .thies import DEFAULT_READER, _validate_serial, stream_thies_wind


@dataclass(frozen=True, slots=True)
class DownwindScanConfig:
    source_enu_m: Vector | None = None
    lidar_enu_m: Vector | None = None
    baseline_azimuth_deg: float | None = None
    baseline_elevation_deg: float | None = None
    near_m: float = 0.0
    far_m: float | None = None
    wind_port: str | None = None
    baseline_roll_deg: float = 0.0
    wind_baud: int = 9600
    wind_north_deg: float = 0.0
    max_wind_age_s: float = 2.0
    wind_reader: str = str(DEFAULT_READER)
    outlet_range_m: float | None = None
    height_m: float = 0.0

    def __post_init__(self) -> None:
        _validate_site(self)
        _finite("near_m", self.near_m)
        _finite("far_m", self.far_m)
        if not 0 <= self.near_m < self.far_m:
            raise ValueError("require 0 <= near_m < far_m")
        _finite("height_m", self.height_m)
        if self.height_m < 0:
            raise ValueError("height_m must be nonnegative")
        if not isinstance(self.wind_port, str) or not self.wind_port:
            raise ValueError("wind_port must be a serial device path")
        if not isinstance(self.wind_reader, str) or not self.wind_reader:
            raise ValueError("wind_reader must be a Thies reader script path")
        _validate_serial(self.wind_baud, self.wind_north_deg)
        _finite("max_wind_age_s", self.max_wind_age_s)
        if self.max_wind_age_s <= 0:
            raise ValueError("max_wind_age_s must be positive")


class DownwindSweep:
    """Convert elapsed sweep time and the latest wind into baseline-frame targets."""

    def __init__(self, config: DownwindScanConfig, durations, latest, log=None):
        if not durations or any(not math.isfinite(value) or value <= 0 for value in durations):
            raise ValueError("downwind sweep requires positive segment durations")
        total_s = sum(durations)
        self.config = config
        self.outlet, self.lidar, self.axes = _site_geometry(config)
        self.approach_s = durations[0] if len(durations) > 1 else 0.0
        self.sweep_s = total_s - self.approach_s
        if not math.isfinite(total_s) or self.sweep_s <= 0:
            raise ValueError("timing must allow a finite near-to-far sweep")
        self.latest = latest
        self.log = log
        self.last_wind_at = None
        self.last_azimuth = None
        self.aim_upwind = None
        self.start = None

    def position(self, elapsed_s: float, wind: WindReading, *, upwind=None) -> Vector:
        fraction = min(1.0, max(0.0, (elapsed_s - self.approach_s) / self.sweep_s))
        distance = self.config.near_m + fraction * (self.config.far_m - self.config.near_m)
        if upwind is None:
            upwind = self._select_side(wind)
        return self._offset(distance, wind, upwind)

    def _offset(self, distance, wind, upwind):
        east, north, up = self.outlet
        aim_east, aim_north = _scan_direction(wind, upwind)
        return east + distance * aim_east, north + distance * aim_north, up + self.config.height_m

    def _select_side(self, wind):
        # A straight traverse stays forward if both of its endpoints do.
        for upwind in (False, True):
            if all(_in_forward_half(self._offset(distance, wind, upwind), self.lidar, self.axes[0])
                   for distance in (self.config.near_m, self.config.far_m)):
                return upwind
        raise ValueError("The live scan extends outside the forward half of the outlet zero on either side.")

    def __call__(self, elapsed_s: float, origin: tuple[float, float]) -> tuple[float, float] | None:
        """Return pointing angles, or request a hold while the wind is calm."""
        sample = self.latest()
        if sample is None or monotonic() - sample.received_at > self.config.max_wind_age_s:
            raise RuntimeError("No recent usable wind reading for downwind sweep")
        if self.start is None:
            self.start = _outlet_height_start(origin, self.outlet, self.lidar, self.axes)
        wind = sample.reading
        upwind = self._select_side(wind) if wind.wind_from_deg is not None else None
        if self.aim_upwind is None:
            self.aim_upwind = upwind
        if self.log and sample.received_at != self.last_wind_at:
            self.log("wind", received_monotonic_s=sample.received_at,
                     speed_m_s=wind.speed_m_s, wind_from_deg=wind.wind_from_deg, aim_upwind=self.aim_upwind)
        self.last_wind_at = sample.received_at
        # Keep the selected side for this run. A wind change can move the mirror
        # across the outlet and abruptly reverse the pointing direction.
        if upwind is None or upwind != self.aim_upwind:
            return None
        position = self.position(elapsed_s, wind, upwind=upwind)
        if elapsed_s < self.approach_s:
            position = _interpolate_position(self.start, position, elapsed_s / self.approach_s)
        azimuth, elevation, _ = _pointing(position, self.lidar, self.axes)
        if abs(azimuth) >= 90:
            raise ValueError("The live target is outside the forward half of the outlet zero.")
        previous = origin[0] if self.last_azimuth is None else self.last_azimuth
        if abs(azimuth - previous) >= 180:
            raise ValueError("the downwind sweep crosses the mount's ±180 degree azimuth seam")
        self.last_azimuth = azimuth
        return azimuth, elevation


@contextmanager
def wind_targets(config: DownwindScanConfig, durations, cancel, log=None):
    """Wait for fresh wind before allowing the sweep to arm."""
    with stream_thies_wind(Path(config.wind_reader), config.wind_port,
                           config.wind_baud, config.wind_north_deg) as latest:
        deadline = monotonic() + 5.0
        while not cancel.is_set():
            sample = latest()
            if sample is not None and monotonic() - sample.received_at <= config.max_wind_age_s:
                yield DownwindSweep(config, durations, latest, log)
                return
            if monotonic() >= deadline:
                raise RuntimeError("No usable wind reading received before the downwind sweep")
            cancel.wait(0.05)
        raise InterruptedError("Downwind sweep canceled before start")
