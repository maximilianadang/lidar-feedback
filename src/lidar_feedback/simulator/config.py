"""Experiment parameters. Positions and velocities use east, north, up."""

from __future__ import annotations

import math
from dataclasses import dataclass, field, fields

from ..scan import SCAN_PATTERNS, Vector, _coordinates, _finite
from .policies import POLICIES
from .tracking import TRACKERS

# lidarmeasure's T2 measurement gates.
LIGHT_M_S = 299_792_458.0
GATE_PS = 800
GATE_M = LIGHT_M_S * (GATE_PS * 1e-12) / 2
PERIOD = 0.1  # Seconds per mount command and lidar exposure.
# Keep the ordered tuples used by existing Python callers and archived comparisons.
ESTIMATORS = tuple(TRACKERS)
SCAN_POLICIES = tuple(POLICIES)
MEASUREMENT_SOURCES = {"concentration": "Equivalent concentration", "photons": "Photon counts"}


def _switches(events, choices, label):
    ordered = []
    for tick, name in events:
        if (type(tick) is not int or tick < 0 or name not in choices
                or (ordered and tick < ordered[-1][0])):
            raise ValueError(f"{label} switches require ordered, nonnegative ticks and a known selection.")
        ordered.append((tick, name))
    return tuple(ordered)


@dataclass(frozen=True)
class FixedPlane:
    """Scan center, normal and waypoints in the simulator's local ENU frame."""

    center: Vector
    normal: Vector
    path: tuple[Vector, ...]
    outlet_floor: bool = False

    def __post_init__(self):
        object.__setattr__(self, "center", _coordinates("scan center", self.center))
        normal = _coordinates("scan normal", self.normal)
        if normal[2] != 0 or not math.isclose(math.hypot(*normal), 1):
            raise ValueError("The scan plane requires a horizontal unit normal.")
        object.__setattr__(self, "normal", normal)
        object.__setattr__(self, "path", tuple(_coordinates("scan waypoint", row) for row in self.path))


@dataclass(frozen=True)
class FieldPreview:
    """Controller and height settings captured from the field command."""

    period_s: float
    timeout_s: float
    kp: float
    speed_limit_deg_s: float
    deadband_deg: float
    settle_samples: int
    outlet_height_offset_m: float = 0.0
    stop_at_end: bool = False
    fixed_plane: FixedPlane | None = None
    recorded_until_s: float | None = None
    aim_upwind: bool | None = None
    traverse_height_m: float = 0.0
    mount_samples: tuple[Vector, ...] = ()  # Time, lower joint, upper joint in simulator signs.
    target_samples: tuple[Vector, ...] = ()  # Time, commanded azimuth, commanded elevation.
    wind_samples: tuple[Vector, ...] = ()  # Time, east and north wind velocity.

    def __post_init__(self):
        for name in ("period_s", "timeout_s", "kp", "speed_limit_deg_s", "deadband_deg"):
            value = getattr(self, name)
            _finite(name, value)
            if value <= 0:
                raise ValueError(f"{name} must be positive.")
        if type(self.settle_samples) is not int or self.settle_samples < 1:
            raise ValueError("settle_samples must be a positive integer.")
        if type(self.stop_at_end) is not bool:
            raise ValueError("stop_at_end must be a boolean.")
        if self.aim_upwind is not None and type(self.aim_upwind) is not bool:
            raise ValueError("aim_upwind must be a boolean.")
        _finite("outlet_height_offset_m", self.outlet_height_offset_m)
        _finite("traverse_height_m", self.traverse_height_m)
        if self.traverse_height_m < 0:
            raise ValueError("Traverse height above the outlet must be nonnegative.")
        if self.recorded_until_s is not None:
            _finite("recorded_until_s", self.recorded_until_s)
            if self.recorded_until_s <= 0:
                raise ValueError("Recorded duration must be positive.")
        if isinstance(self.fixed_plane, dict):
            object.__setattr__(self, "fixed_plane", FixedPlane(**self.fixed_plane))
        elif self.fixed_plane is not None and not isinstance(self.fixed_plane, FixedPlane):
            raise ValueError("Expected a fixed scan plane object.")
        for name in ("mount_samples", "target_samples", "wind_samples"):
            samples = tuple(_coordinates(name, row) for row in getattr(self, name))
            if samples and (samples[0][0] < 0 or any(a[0] >= b[0] for a, b in zip(samples, samples[1:]))):
                raise ValueError(f"{name} requires increasing nonnegative timestamps.")
            object.__setattr__(self, name, samples)
        if self.mount_samples and self.mount_samples[0][0] != 0:
            raise ValueError("Mount samples must start at zero.")


@dataclass(frozen=True)
class Experiment:
    mode: str = "follow"
    start_pointing: str = "outlet"
    separation_m: float = 14
    outlet_bearing_deg: float = 0
    height_m: float = 1.5
    baseline_azimuth_deg: float | None = None
    baseline_elevation_deg: float = 0
    baseline_roll_deg: float = 0
    wind_enu_m_s: Vector = (1.4, 0.15, 0.03)
    # Particles share the gas exit velocity. The example gas speed is from Adrian's outlet model.
    outlet_velocity_enu_m_s: Vector = (15.58, 0, 3.12)
    release_s: float = 8
    tail_s: float = 4
    mass_rate_mg_s: float = 5000
    parcels: int = 5000
    seed: int = 42
    outlet_radius_m: float = 0.033
    entrainment_s: float = 0.45
    settling_m_s: float = 0.035
    diffusivity_m2_s: float = 0.035
    calm_bearing_deg: float = 90
    section_m: float = 6
    width_m: float = 5
    height_span_m: float = 1.6
    slab_m: float = 0.65
    rows: int = 3
    columns: int = 5
    approach_s: float = 4
    segment_s: float = 1.8
    near_m: float = 2
    far_m: float = 10
    traverse_s: float = 23
    path_csv: str = ""
    kernel_m: float = 0.18
    track_threshold_mg_m3: float = 0.02
    range_bins: int = 1200
    motor_tau_s: float = 0
    slew_limit: bool = field(default=True, kw_only=True)
    pulse_rate_hz: int = 10_000_000
    pulse_width_ns: float = field(default=3.5, kw_only=True)  # Optical intensity FWHM.
    estimator: str = "fixed_gain"
    initial_sigma_m: float = 0.5
    process_sigma_m_sqrt_s: float = 0.2  # Centroid model error in m/√s per axis.
    range_sigma_m: float = 0.35  # Error of one accepted range as a centroid observation.
    estimator_switches: tuple[tuple[int, str], ...] = ()  # Applied after the indicated tick.
    scan_policy: str = "centroid"
    flank_span_m: float = 2.0  # Peak-to-peak crosswind command.
    flank_period_s: float = 8.0
    scan_policy_switches: tuple[tuple[int, str], ...] = ()
    measurement_source: str = field(default="concentration", kw_only=True)
    photon_reference_counts: float = field(default=1.0, kw_only=True)
    photon_background_cps: float = field(default=6250.0, kw_only=True)
    photon_mass_extinction_m2_kg: float = field(default=3798.63, kw_only=True)
    photon_threshold_counts: float = field(default=5.0, kw_only=True)  # Excess above mean background per bin.
    photon_seed: int | tuple[int, ...] = field(default=20261125, kw_only=True)
    field_preview: FieldPreview | None = field(default=None, kw_only=True)

    def __post_init__(self):
        if isinstance(self.field_preview, dict):
            object.__setattr__(self, "field_preview", FieldPreview(**self.field_preview))
        elif self.field_preview is not None and not isinstance(self.field_preview, FieldPreview):
            raise ValueError("Expected an object for the field preview settings.")
        for name in ("wind_enu_m_s", "outlet_velocity_enu_m_s"):
            object.__setattr__(self, name, _coordinates(name, getattr(self, name)))
        exempt = {"mode", "start_pointing", "path_csv", "wind_enu_m_s", "outlet_velocity_enu_m_s",
                  "estimator", "estimator_switches", "scan_policy", "scan_policy_switches",
                  "measurement_source", "photon_seed", "slew_limit", "field_preview"}
        if type(self.slew_limit) is not bool:
            raise ValueError("slew_limit must be true or false.")
        for field in fields(self):
            if field.name == "baseline_azimuth_deg" and self.baseline_azimuth_deg is None:
                continue
            if field.name not in exempt:
                _finite(field.name, getattr(self, field.name))
        if self.mode not in ("follow", *SCAN_PATTERNS, "downwind", "csv"):
            raise ValueError("Select plume following, bowtie, raster, downwind traverse, or CSV scan.")
        if self.estimator not in TRACKERS:
            raise ValueError("Unknown plume estimator.")
        if self.measurement_source not in MEASUREMENT_SOURCES:
            raise ValueError("Unknown lidar measurement source.")
        if self.scan_policy not in POLICIES:
            raise ValueError("Unknown plume scan policy.")
        for key, choices in (("estimator", TRACKERS), ("scan_policy", POLICIES)):
            field_name = key + "_switches"
            switches = _switches(getattr(self, field_name), choices, key)
            if switches and self.mode != "follow":
                raise ValueError("Live switches require Follow plume mode.")
            object.__setattr__(self, field_name, switches)
        if self.mode != "follow" and self.scan_policy != "centroid":
            raise ValueError("The centroid and breadth policy requires Follow plume mode.")
        if self.start_pointing not in ("outlet", "baseline"):
            raise ValueError("start_pointing must be outlet or baseline.")
        if self.mode == "follow" and self.start_pointing != "outlet":
            raise ValueError("Plume following starts at the outlet.")
        if not isinstance(self.path_csv, str):
            raise TypeError("path_csv must contain CSV text.")
        if self.pulse_rate_hz not in (1_000_000, 10_000_000):
            raise ValueError("Select a laser pulse rate of 1 MHz or 10 MHz.")
        for name in (
            "height_m",
            "pulse_width_ns",
            "entrainment_s",
            "section_m",
            "width_m",
            "height_span_m",
            "slab_m",
            "segment_s",
            "traverse_s",
            "kernel_m",
            "track_threshold_mg_m3",
            "photon_threshold_counts",
            "initial_sigma_m",
            "range_sigma_m",
            "flank_span_m",
            "flank_period_s",
        ):
            if getattr(self, name) <= 0:
                raise ValueError(f"{name} must be positive.")
        for name in (
            "separation_m",
            "release_s",
            "tail_s",
            "mass_rate_mg_s",
            "outlet_radius_m",
            "settling_m_s",
            "diffusivity_m2_s",
            "motor_tau_s",
            "process_sigma_m_sqrt_s",
            "photon_reference_counts",
            "photon_background_cps",
            "photon_mass_extinction_m2_kg",
        ):
            if getattr(self, name) < 0:
                raise ValueError(f"{name} must be nonnegative.")
        for name, low, high in (
            ("parcels", 1, 50_000),
            ("rows", 1, 101),
            ("columns", 2, 101),
            ("range_bins", 2, 16_384),
            ("seed", 0, 2**32 - 1),
        ):
            value = getattr(self, name)
            if type(value) is not int or not low <= value <= high:
                raise ValueError(f"{name} must be an integer from {low} to {high}.")
        # A comparison appends geometry, estimator and policy indices to its base RNG seed.
        seed = self.photon_seed
        words = tuple(seed) if isinstance(seed, (list, tuple)) else (seed,)
        if not words or any(type(word) is not int or not 0 <= word < 2**32 for word in words):
            raise ValueError("photon_seed requires one or more unsigned 32-bit integers.")
        if isinstance(seed, list):
            object.__setattr__(self, "photon_seed", words)
        if not 0 <= self.near_m < self.far_m:
            raise ValueError("Require 0 ≤ near distance < far distance.")
        if self.approach_s < 0 or (self.approach_s == 0 and self.mode in SCAN_PATTERNS):
            raise ValueError("Approach time cannot be negative. Bowtie and raster scans require a positive approach time.")
        if self.field_preview and self.source[2] < 0:
            raise ValueError("The outlet is below ground at the configured LiDAR height.")
        if self.baseline_azimuth_deg is not None and not 0 <= self.baseline_azimuth_deg <= 360:
            raise ValueError("Baseline azimuth must be between 0 and 360°.")
        if not -90 <= self.baseline_elevation_deg <= 90:
            raise ValueError("Baseline elevation must be between −90 and 90°.")

    @property
    def has_release(self) -> bool:
        return self.release_s > 0 and self.mass_rate_mg_s > 0

    @property
    def source(self) -> Vector:
        bearing = math.radians(self.outlet_bearing_deg)
        offset = self.field_preview.outlet_height_offset_m if self.field_preview else 0.0
        return (
            self.separation_m * math.sin(bearing),
            self.separation_m * math.cos(bearing),
            self.height_m + offset,
        )

    @property
    def transport_velocity(self) -> Vector:
        east, north, up = self.wind_enu_m_s
        return east, north, up - self.settling_m_s

    @property
    def unambiguous_range_m(self) -> float:
        return LIGHT_M_S / (2 * self.pulse_rate_hz)

    @property
    def pulse_fwhm_m(self) -> float:
        return self.pulse_width_ns * (1e-9 * LIGHT_M_S / 2)

    @property
    def pulse_sigma_m(self) -> float:
        return self.pulse_fwhm_m / math.sqrt(8 * math.log(2))
