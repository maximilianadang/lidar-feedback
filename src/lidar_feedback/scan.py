"""Project a vertical, crosswind raster into the mount's saved baseline frame."""

from __future__ import annotations

import math
from dataclasses import dataclass

Vector = tuple[float, float, float]


def _finite(name: str, value: float) -> None:
    if type(value) not in (int, float) or not math.isfinite(value):
        raise ValueError(f"{name} must be a finite number")


def _coordinates(name: str, value: Vector) -> Vector:
    if not isinstance(value, (list, tuple)) or len(value) != 3:
        raise ValueError(f"{name} must contain east, north, and up in meters")
    for component in value:
        _finite(name, component)
    return tuple(value)


def _bearing(name: str, value: float) -> None:
    _finite(name, value)
    if not 0 <= value <= 360:
        raise ValueError(f"{name} must be between 0 and 360 degrees")


def _validate_site(config) -> None:
    elevation = config.baseline_elevation_deg
    if config.outlet_range_m is None:
        for name in ("source_enu_m", "lidar_enu_m"):
            object.__setattr__(config, name, _coordinates(name, getattr(config, name)))
        _bearing("baseline_azimuth_deg", config.baseline_azimuth_deg)
        _finite("baseline_elevation_deg", elevation)
    else:
        _finite("outlet_range_m", config.outlet_range_m)
        if config.outlet_range_m <= 0:
            raise ValueError("outlet_range_m must be positive")
        if any(value is not None for value in (
            config.source_enu_m, config.lidar_enu_m, config.baseline_azimuth_deg,
        )):
            raise ValueError("outlet_range_m cannot be combined with ENU positions or baseline_azimuth_deg")
        elevation = 0.0 if elevation is None else elevation
        _finite("baseline_elevation_deg", elevation)
        if abs(elevation) == 90:
            raise ValueError("outlet_range_m requires a zero beam with a horizontal heading")
    if not -90 <= elevation <= 90:
        raise ValueError("baseline_elevation_deg must be between -90 and 90 degrees")
    _finite("baseline_roll_deg", config.baseline_roll_deg)


@dataclass(frozen=True, slots=True)
class WindReading:
    speed_m_s: float
    wind_from_deg: float

    def __post_init__(self) -> None:
        _finite("speed_m_s", self.speed_m_s)
        if self.speed_m_s <= 0:
            raise ValueError("a scan requires positive wind speed to define a downwind direction")
        _bearing("wind_from_deg", self.wind_from_deg)


@dataclass(frozen=True, slots=True)
class ScanConfig:
    source_enu_m: Vector | None = None
    lidar_enu_m: Vector | None = None
    baseline_azimuth_deg: float | None = None
    baseline_elevation_deg: float | None = None
    downwind_m: float | None = None
    width_m: float | None = None
    height_offsets_m: tuple[float, ...] | None = None
    samples_per_row: int | None = None
    approach_duration_s: float | None = None
    segment_duration_s: float | None = None
    baseline_roll_deg: float = 0.0
    outlet_range_m: float | None = None

    def __post_init__(self) -> None:
        _validate_site(self)
        for name in ("downwind_m", "width_m", "approach_duration_s", "segment_duration_s"):
            value = getattr(self, name)
            _finite(name, value)
            if value <= 0:
                raise ValueError(f"{name} must be positive")
        heights = self.height_offsets_m
        if not isinstance(heights, (list, tuple)) or not heights:
            raise ValueError("height_offsets_m must contain at least one height")
        for height in heights:
            _finite("height_offsets_m", height)
        object.__setattr__(self, "height_offsets_m", tuple(heights))
        if type(self.samples_per_row) is not int or self.samples_per_row < 2:
            raise ValueError("samples_per_row must be an integer of at least 2")


@dataclass(frozen=True, slots=True)
class Waypoint:
    position_enu_m: Vector
    azimuth_deg: float
    elevation_deg: float
    duration_s: float
    range_m: float


def _baseline_axes(config) -> tuple[Vector, Vector, Vector]:
    az = math.radians(config.baseline_azimuth_deg or 0.0)
    el = math.radians(config.baseline_elevation_deg or 0.0)
    roll = math.radians(config.baseline_roll_deg)
    sin_az, cos_az = math.sin(az), math.cos(az)
    sin_el, cos_el = math.sin(el), math.cos(el)
    sin_roll, cos_roll = math.sin(roll), math.cos(roll)
    front = sin_az * cos_el, cos_az * cos_el, sin_el
    level_right = cos_az, -sin_az, 0.0
    level_up = -sin_az * sin_el, -cos_az * sin_el, cos_el
    right = tuple(r * cos_roll - u * sin_roll for r, u in zip(level_right, level_up))
    up = tuple(u * cos_roll + r * sin_roll for r, u in zip(level_right, level_up))
    return front, right, up


def _site_geometry(config):
    axes = _baseline_axes(config)
    if config.outlet_range_m is None:
        return config.source_enu_m, config.lidar_enu_m, axes
    # The horizontal projection of zero defines local north, with gravity defining up.
    outlet = tuple(config.outlet_range_m * component for component in axes[0])
    return outlet, (0.0, 0.0, 0.0), axes


def _pointing(position: Vector, lidar: Vector, axes) -> tuple[float, float, float]:
    offset = tuple(a - b for a, b in zip(position, lidar))
    range_m = math.hypot(*offset)
    front, right, up = (sum(a * b for a, b in zip(axis, offset)) for axis in axes)
    horizontal_m = math.hypot(front, right)
    if not math.isfinite(range_m) or horizontal_m <= 1e-12 * max(1.0, range_m):
        raise ValueError("a scan point has undefined azimuth in the mount baseline frame")
    return math.degrees(math.atan2(right, front)), math.degrees(math.atan2(up, horizontal_m)), range_m


def _downwind(wind: WindReading) -> tuple[float, float]:
    bearing = math.radians(wind.wind_from_deg % 360)
    return -math.sin(bearing), -math.cos(bearing)


def plan_scan(config: ScanConfig, wind: WindReading) -> tuple[Waypoint, ...]:
    """Return one pass with alternating crosswind rows at the requested heights."""
    downwind_east, downwind_north = _downwind(wind)
    # Right-hand side when looking downwind.
    crosswind_east, crosswind_north = downwind_north, -downwind_east
    (source_east, source_north, source_up), lidar, axes = _site_geometry(config)
    center_east = source_east + config.downwind_m * downwind_east
    center_north = source_north + config.downwind_m * downwind_north
    waypoints = []
    last_column = config.samples_per_row - 1
    for row, height in enumerate(config.height_offsets_m):
        columns = range(last_column, -1, -1) if row % 2 else range(config.samples_per_row)
        for column in columns:
            crosswind_m = config.width_m * (column / last_column - 0.5)
            position = (
                center_east + crosswind_m * crosswind_east,
                center_north + crosswind_m * crosswind_north,
                source_up + height,
            )
            azimuth, elevation, range_m = _pointing(position, lidar, axes)
            if waypoints and abs(azimuth - waypoints[-1].azimuth_deg) >= 180:
                raise ValueError("the scan crosses the mount's ±180 degree azimuth seam")
            duration = config.segment_duration_s if waypoints else config.approach_duration_s
            waypoints.append(Waypoint(position, azimuth, elevation, duration, range_m))
    return tuple(waypoints)
