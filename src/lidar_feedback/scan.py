"""Plan fixed downwind sweeps in the mount's saved baseline frame."""

from __future__ import annotations

import math
from bisect import bisect_right
from dataclasses import dataclass, replace
from itertools import accumulate

Vector = tuple[float, float, float]
SCAN_PATTERNS = ("bowtie", "raster")
# The normal Astromount positioning deadband covers AM5N coordinate quantization.
_START_HEIGHT_TOLERANCE_DEG = 0.01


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
    """Horizontal wind speed and a meteorological bearing when wind is present."""

    speed_m_s: float
    wind_from_deg: float | None = None

    def __post_init__(self) -> None:
        _finite("speed_m_s", self.speed_m_s)
        if self.speed_m_s < 0:
            raise ValueError("wind speed must be nonnegative")
        if self.speed_m_s == 0:
            object.__setattr__(self, "wind_from_deg", None)
        else:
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
    pattern: str = "bowtie"

    def __post_init__(self) -> None:
        _validate_site(self)
        if self.pattern not in SCAN_PATTERNS:
            raise ValueError("pattern must be bowtie or raster")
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
        if self.pattern == "bowtie" and min(heights) == max(heights):
            raise ValueError("a bowtie requires two distinct height_offsets_m")
        if self.pattern == "raster" and (type(self.samples_per_row) is not int or self.samples_per_row < 2):
            raise ValueError("samples_per_row must be an integer of at least 2")


@dataclass(frozen=True, slots=True)
class Waypoint:
    position_enu_m: Vector
    azimuth_deg: float
    elevation_deg: float
    duration_s: float
    range_m: float


@dataclass(frozen=True, slots=True)
class _FixedPlan:
    center: Vector
    normal: tuple[float, float]
    waypoints: tuple[Waypoint, ...]
    aim_upwind: bool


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


def _in_forward_half(position, lidar, front) -> bool:
    offset = tuple(a - b for a, b in zip(position, lidar))
    return sum(a * b for a, b in zip(front, offset)) > 1e-12 * max(1.0, math.hypot(*offset))


def _outlet_height_start(origin, outlet, lidar, axes) -> Vector:
    """Locate the starting ray at the outlet's slant range."""
    if abs(origin[0]) >= 90:
        raise ValueError("The mount is outside the forward half of the outlet zero. Return to zero before scanning.")
    azimuth, elevation = map(math.radians, origin)
    ray = (math.cos(elevation) * math.cos(azimuth), math.cos(elevation) * math.sin(azimuth),
           math.sin(elevation))
    distance = math.dist(lidar, outlet)
    point = tuple(pivot + distance * sum(component * axis for component, axis in zip(ray, coord))
                  for pivot, coord in zip(lidar, zip(*axes)))
    height_error = outlet[2] - point[2]
    tolerance = distance * math.sin(math.radians(_START_HEIGHT_TOLERANCE_DEG))
    if height_error > tolerance + 1e-9:
        raise ValueError(f"The mount starts below outlet height by {height_error:.3g} m at the outlet range. "
                         "Return to the outlet zero before scanning.")
    return point[0], point[1], max(point[2], outlet[2])


def _interpolate_position(start, end, fraction) -> Vector:
    return tuple(a + fraction * (b - a) for a, b in zip(start, end))


class FixedSweep:
    """Follow straight segments between the fixed scan's ENU waypoints."""

    def __init__(self, outlet, lidar, axes, points, durations):
        self.outlet, self.lidar, self.axes = outlet, lidar, axes
        self.points = tuple(points)
        self.times = (0.0, *accumulate(durations))
        if len(self.times) != len(self.points) + 1 or not self.points:
            raise ValueError("Fixed scan geometry must match the waypoint schedule.")
        if any(point[2] < outlet[2] - 1e-9 for point in self.points):
            raise ValueError("Fixed scan points must be at or above outlet height.")
        self.start = None

    def __call__(self, elapsed_s, origin):
        if self.start is None:
            self.start = _outlet_height_start(origin, self.outlet, self.lidar, self.axes)
        index = min(bisect_right(self.times, elapsed_s) - 1, len(self.points) - 1)
        begin, end = self.times[index:index + 2]
        fraction = min(1.0, (elapsed_s - begin) / (end - begin))
        start = self.points[index - 1] if index else self.start
        azimuth, elevation, _ = _pointing(_interpolate_position(start, self.points[index], fraction),
                                         self.lidar, self.axes)
        if abs(azimuth) >= 90:
            raise ValueError("The fixed target is outside the forward half of the outlet zero.")
        return azimuth, elevation


def _downwind(wind: WindReading) -> tuple[float, float]:
    if wind.wind_from_deg is None:
        raise ValueError("a scan requires positive wind speed to define a downwind direction")
    bearing = math.radians(wind.wind_from_deg % 360)
    return -math.sin(bearing), -math.cos(bearing)


def _scan_direction(wind: WindReading, upwind: bool) -> tuple[float, float]:
    east, north = _downwind(wind)
    return (-east, -north) if upwind else (east, north)


def _scan_plane(config: ScanConfig, wind: WindReading, outlet: Vector, lidar: Vector, *, upwind: bool):
    """Return the outlet-height point and horizontal normal of the scan plane."""
    de, dn = _scan_direction(wind, upwind)
    center = outlet[0] + config.downwind_m * de, outlet[1] + config.downwind_m * dn, outlet[2]
    if config.pattern == "bowtie":
        east, north = center[0] - lidar[0], center[1] - lidar[1]
        horizontal_range = math.hypot(east, north)
        if horizontal_range <= 1e-12:
            raise ValueError("the bowtie center must have a horizontal bearing from the LiDAR")
        return center, (east / horizontal_range, north / horizontal_range)
    return center, (de, dn)


def _scan_offsets(config: ScanConfig):
    if config.pattern == "bowtie":
        half_width = config.width_m / 2
        bottom, top = min(config.height_offsets_m), max(config.height_offsets_m)
        bottom_left = (-half_width, bottom)
        yield from (bottom_left, (half_width, top), (half_width, bottom), (-half_width, top), bottom_left)
        return
    last_column = config.samples_per_row - 1
    for row, height in enumerate(config.height_offsets_m):
        columns = range(last_column, -1, -1) if row % 2 else range(config.samples_per_row)
        for column in columns:
            yield config.width_m * (column / last_column - 0.5), height


def _scan_positions(config, center, normal):
    normal_east, normal_north = normal
    for across, height in _scan_offsets(config):
        position = center[0] + across * normal_north, center[1] - across * normal_east, center[2] + height
        yield position


def _set_bottom_height(config: ScanConfig, height_m: float) -> ScanConfig:
    _finite("height_m", height_m)
    if height_m < 0:
        raise ValueError("height_m must be nonnegative")
    bottom = min(config.height_offsets_m)
    return replace(config, height_offsets_m=tuple(height_m + (height - bottom)
                                                   for height in config.height_offsets_m))


def _lift_scan(config: ScanConfig) -> ScanConfig:
    """Raise the entire pattern to the outlet floor while preserving its height span."""
    return _set_bottom_height(config, 0.0) if min(config.height_offsets_m) < 0 else config


def _plan_side(config, wind, outlet, lidar, axes, *, upwind):
    center, normal = _scan_plane(config, wind, outlet, lidar, upwind=upwind)
    waypoints = []
    for position in _scan_positions(config, center, normal):
        azimuth, elevation, range_m = _pointing(position, lidar, axes)
        if waypoints and abs(azimuth - waypoints[-1].azimuth_deg) >= 180:
            raise ValueError("the scan crosses the mount's ±180 degree azimuth seam")
        duration = config.segment_duration_s if waypoints else config.approach_duration_s
        waypoints.append(Waypoint(position, azimuth, elevation, duration, range_m))
    if any(not _in_forward_half(point.position_enu_m, lidar, axes[0]) for point in waypoints):
        raise ValueError("The fixed scan extends outside the forward half of the outlet zero.")
    return _FixedPlan(center, normal, tuple(waypoints), upwind)


def _fixed_plan(config: ScanConfig, wind: WindReading) -> _FixedPlan:
    config = _lift_scan(config)
    site = _site_geometry(config)
    try:
        return _plan_side(config, wind, *site, upwind=False)
    except ValueError as downwind_error:
        if wind.wind_from_deg is None:
            raise
        try:
            return _plan_side(config, wind, *site, upwind=True)
        except ValueError:
            raise downwind_error from None


def plan_scan(config: ScanConfig, wind: WindReading) -> tuple[Waypoint, ...]:
    """Generate a timed bowtie or raster from one wind bearing."""
    return _fixed_plan(config, wind).waypoints
