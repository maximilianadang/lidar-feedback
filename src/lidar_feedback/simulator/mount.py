"""AM5N baseline-frame kinematics and sampled joint-rate control used by lidarmove."""

from __future__ import annotations

import csv
import math
from functools import partial
from io import StringIO
from time import monotonic
from types import SimpleNamespace

import numpy as np

from ..downwind import DownwindScanConfig, DownwindSweep
from ..scan import SCAN_PATTERNS, FixedSweep, ScanConfig, WindReading, _baseline_axes, _downwind, _fixed_plan
from ..thies import WindSample
from .config import PERIOD, Experiment
from .policies import POLICIES
from .tracking import make_tracker

ASTROMOUNT_REV = "586e2d035f6e311ec2522aab257cfccc6b92035e"
KP = 0.5
SPEED_LIMIT = 3.0
DEADBAND = 0.01
SETTLE_SAMPLES = 3
SETTLE_TIMEOUT = 30.0
SIDEREAL_DEG_S = 360 / 86164.0905
# Median absolute steady rates from the two simultaneous-rate AM5N bench logs.
_RATE_KNOTS = np.floor(np.array([0.0, 0.025, 0.05, 0.10]) / SIDEREAL_DEG_S * 100) / 100 * SIDEREAL_DEG_S
_BENCH_RATES = [0.0, 0.02414003, 0.05001848, 0.09722669]


def plant_rate(command):
    magnitude = np.abs(command)
    fitted = np.interp(magnitude, _RATE_KNOTS, _BENCH_RATES)
    return np.sign(command) * np.where(magnitude <= _RATE_KNOTS[-1], fitted, magnitude)


def body_ray(lower_deg: float, upper_deg: float) -> np.ndarray:
    """Plate +X in the baseline front/right/down frame, Ry(lower) Rz(−upper)."""
    p, y = math.radians(lower_deg), math.radians(-upper_deg)
    return np.array([math.cos(p) * math.cos(y), math.sin(y), -math.sin(p) * math.cos(y)])


def inverse(azimuth: float, elevation: float, *, allow_rear=False) -> tuple[float, float]:
    """Canonical IK for the mount's simulated joint signs."""
    a, e = math.radians(azimuth % 360), math.radians(elevation)
    front, right, up = math.cos(e) * math.cos(a), math.cos(e) * math.sin(a), math.sin(e)
    if not -90 <= elevation <= 90 or (not allow_rear and front <= 1e-12):
        raise ValueError(
            "Target is outside the mount's front-facing workspace. Change the baseline or scan geometry."
        )
    radius = math.hypot(front, up)
    pitch = math.degrees(math.atan2(up, front)) if radius > 1e-12 else 0.0
    return pitch, -math.degrees(math.atan2(right, radius))


def pointing(ray_frd) -> tuple[float, float]:
    front, right, down = ray_frd
    return math.degrees(math.atan2(right, front)), math.degrees(
        math.atan2(-down, math.hypot(front, right))
    )


class Mount:
    def __init__(self, tau_s=0.0, *, slew_limit=True, kp=KP, speed_limit=SPEED_LIMIT,
                 deadband=DEADBAND, solve=inverse):
        self.joints = np.zeros(2)
        self.rates = np.zeros(2)
        self.command = np.zeros(2)
        self.tau_s = tau_s
        self.slew_limit = slew_limit
        self.kp = kp
        self.speed_limit = speed_limit
        self.deadband = deadband
        self.solve = solve
        self.settled_ticks = 0

    def update_command(self, angles, final: bool):
        error = np.asarray(self.solve(*angles)) - self.joints
        in_band = np.abs(error) <= self.deadband
        raw = np.where(in_band, 0, self.kp * error)
        if self.slew_limit:
            raw = np.clip(raw, -self.speed_limit, self.speed_limit)
        # Mount.jog floors the positive :Rv argument to 0.01 times sidereal.
        self.command = (
            np.sign(raw) * (np.floor(np.abs(raw) / SIDEREAL_DEG_S * 100) / 100) * SIDEREAL_DEG_S
        )
        stationary = np.max(np.abs(self.rates)) < 1e-4
        self.settled_ticks = self.settled_ticks + 1 if final and all(in_band) and stationary else 0

    def advance(self, dt):
        """Integrate the held rate command exactly, with optional first-order motor lag."""
        target = plant_rate(self.command)
        if self.tau_s == 0:
            self.rates = target
            self.joints += self.rates * dt
        else:
            response = -math.expm1(-dt / self.tau_s)
            self.joints += target * dt + (self.rates - target) * self.tau_s * response
            self.rates += (target - self.rates) * response


def _csv_targets(source: str):
    reader = csv.reader(StringIO(source), strict=True)
    rows = []
    try:
        if next(reader, None) != ["az", "el", "duration"]:
            raise ValueError("The motion CSV needs the header az,el,duration.")
        for row in reader:
            try:
                az, el, duration = map(float, row)
                if not all(map(math.isfinite, (az, el, duration))) or duration <= 0:
                    raise ValueError
            except ValueError as exc:
                raise ValueError(
                    f"Invalid angle or duration on motion CSV line {reader.line_num}."
                ) from exc
            rows.append((az, el, duration))
    except csv.Error as exc:
        raise ValueError(f"Invalid motion CSV on line {reader.line_num}: {exc}") from exc
    if not rows:
        raise ValueError("Add at least one waypoint to the motion CSV.")
    return rows


class Scan:
    """One continuous sweep, in the common survey frame used by both repositories."""

    def __init__(self, cfg: Experiment):
        self.cfg = cfg
        self.solve = partial(inverse, allow_rear=True) if cfg.field_preview and cfg.mode != "follow" else inverse
        self.lidar = np.array([0.0, 0.0, cfg.height_m])
        self.source = np.asarray(cfg.source)
        east, north, _ = cfg.wind_enu_m_s
        speed = math.hypot(east, north)
        calm_hold = cfg.field_preview is not None and cfg.mode == "downwind" and speed == 0
        bearing = math.degrees(math.atan2(east, north)) if speed else cfg.calm_bearing_deg
        # For calm or vertical-only wind the section bearing is an explicit site convention.
        wind = WindReading(speed, (bearing + 180) % 360)
        if speed == 0 and cfg.mode != "bowtie":
            wind = WindReading(1.0, (bearing + 180) % 360)
        de, dn = _downwind(wind)
        self.downwind = np.array([de, dn, 0.0])
        self.normal = self.downwind
        self.cross = np.array([dn, -de, 0.0])
        self.track = make_tracker(cfg, cfg.estimator) if cfg.mode == "follow" else None
        self.policy = cfg.scan_policy if self.track else None
        self.policy_start_s = 0.0
        self.center = self.source.copy() if self.track else self.source + cfg.section_m * self.normal
        heading = cfg.baseline_azimuth_deg
        if heading is None:
            vector = self.center - self.lidar
            heading = (
                math.degrees(math.atan2(vector[0], vector[1])) % 360
                if np.any(vector[:2])
                else bearing % 360
            )
        site = {
            "source_enu_m": cfg.source,
            "lidar_enu_m": tuple(map(float, self.lidar)),
            "baseline_azimuth_deg": heading,
            "baseline_elevation_deg": cfg.baseline_elevation_deg,
            "baseline_roll_deg": cfg.baseline_roll_deg,
        }
        front, right, up = _baseline_axes(SimpleNamespace(**site))
        self.axes = np.array([front, right, -np.asarray(up)])
        self.origin = (0.0, 0.0)
        preview = cfg.field_preview
        self.targets = np.array(preview.target_samples) if preview and preview.target_samples else None
        if cfg.start_pointing == "outlet" and cfg.separation_m > 0:
            self.origin = self.angles_to(self.source)
            if self.origin is None:
                raise ValueError(
                    "The outlet is outside the saved baseline's front-facing workspace. Adjust the baseline azimuth."
                )
        if preview and preview.mount_samples:
            self.origin = pointing(body_ray(*preview.mount_samples[0][1:]))
        self.live = None
        self.fixed = None
        self.path = []
        if self.track:
            self.duration = cfg.release_s + cfg.tail_s
            self.path = [self.track.position(t).tolist() for t in np.linspace(0.0, self.duration, 25)]
            return
        use_outlet_floor = False
        if cfg.mode in SCAN_PATTERNS:
            heights = (0.0, cfg.height_span_m)
            if cfg.mode == "raster":
                heights = ((0.0,) if cfg.rows == 1 else
                           tuple(map(float, np.linspace(*heights, cfg.rows))))
            fixed_scan = ScanConfig(
                **site, downwind_m=cfg.section_m, width_m=cfg.width_m, height_offsets_m=heights,
                samples_per_row=cfg.columns, approach_duration_s=cfg.approach_s,
                segment_duration_s=cfg.segment_s, pattern=cfg.mode,
            )
            plan = _fixed_plan(fixed_scan, wind)
            center = plan.center
            east, north = plan.normal
            self.center = np.array([*center[:2], center[2] + (min(heights) + max(heights)) / 2])
            self.normal = np.array([east, north, 0.0])
            self.cross = np.array([north, -east, 0.0])
            self.path = [p.position_enu_m for p in plan.waypoints]
            rows = [(p.azimuth_deg, p.elevation_deg, p.duration_s) for p in plan.waypoints]
            use_outlet_floor = True
        elif cfg.mode == "csv":
            rows = _csv_targets(cfg.path_csv)
            if cfg.field_preview:
                plane = cfg.field_preview.fixed_plane
                if plane:
                    self.center = np.array(plane.center)
                    self.normal = np.array(plane.normal)
                    self.cross = np.array([self.normal[1], -self.normal[0], 0.0])
                    self.path = list(plane.path)
                    use_outlet_floor = plane.outlet_floor
        else:
            downwind = DownwindScanConfig(
                **site, near_m=cfg.near_m, far_m=cfg.far_m, wind_port="simulation",
                height_m=preview.traverse_height_m if preview else 0.0,
            )
            durations = [cfg.approach_s, cfg.traverse_s] if cfg.approach_s else [cfg.traverse_s]
            scan_wind = WindReading(0) if calm_hold else wind
            self.live = DownwindSweep(downwind, durations, lambda: WindSample(monotonic(), scan_wind))
            if not calm_hold:
                upwind = preview.aim_upwind if preview else None
                self.path = [self.live.position(t, scan_wind, upwind=upwind) for t in (0, sum(durations))]
                self.center = np.mean(self.path, axis=0)
            # The downwind target moves in world coordinates during the traverse.
            rows = [(0.0, 0.0, duration) for duration in durations]
        if use_outlet_floor and self.targets is None:
            self.fixed = FixedSweep(self.source, self.lidar, (front, right, up), self.path,
                                    [row[2] for row in rows])
        self.times = np.cumsum([0.0, *(row[2] for row in rows)])
        self.duration = (preview.recorded_until_s if preview and preview.recorded_until_s is not None
                         else float(self.times[-1]))
        self.angles = np.array(
            [self.origin, *(pointing(body_ray(*self.solve(az, el))) for az, el, _ in rows)]
        )
        if self.live and not (preview and preview.mount_samples):
            # Reject unreachable endpoints before starting the clock.
            for pos in self.path:
                offset = np.asarray(pos) - self.lidar
                if np.linalg.norm(offset) < 1e-10:
                    raise ValueError("A downwind target coincides with the LiDAR pivot.")
                self.solve(*pointing(self.axes @ offset))

    def flank_offset(self, t):
        if self.policy is None or not self.cfg.has_release:
            return 0.0
        offset = POLICIES[self.policy].crosswind_offset
        return offset(self.cfg, t - self.policy_start_s) if offset else 0.0

    def target(self, t):
        if self.targets is not None:
            index = np.searchsorted(self.targets[:, 0], t, side="right") - 1
            return tuple(self.targets[index, 1:]) if index >= 0 else self.origin
        if self.track:
            if t <= 0 or not self.cfg.has_release:
                return self.origin
            center = self.track.position(t)
            if np.linalg.norm(center - self.lidar) < 1e-12:
                return self.origin
            current = self.angles_to(center)
            if current is None:
                return None
            # Lead the moving reference by the nominal P-loop time constant.
            # Ramp the lead in from zero so the first command aims at the outlet.
            lead = min(t, 1 / KP)
            lead_center = self.track.position(t + lead)
            offset = self.flank_offset(t)
            if offset:
                flank = lead_center + offset * self.cross
                angles = self.angles_to(flank)
                if angles is not None:
                    return angles
            return self.angles_to(lead_center) or current
        if self.live:
            return self.live(min(t, self.duration), self.origin) or self.origin
        if self.fixed:
            return self.fixed(t, self.origin)
        return tuple(float(np.interp(t, self.times, column)) for column in self.angles.T)

    def angles_to(self, position):
        offset = self.axes @ (position - self.lidar)
        length = np.linalg.norm(offset)
        if length == 0 or offset[0] <= 1e-12 * length:
            return None
        return pointing(offset)

    def world_ray(self, joints):
        return body_ray(*joints) @ self.axes

    def intersection(self, ray):
        """Return range, crosswind coordinate and height relative to the current section."""
        denominator = float(ray @ self.normal)
        if abs(denominator) < 1e-10:
            return None
        distance = float((self.center - self.lidar) @ self.normal) / denominator
        if distance <= 1e-9:
            return None
        offset = self.lidar + distance * ray - self.center
        return (distance, float(offset @ self.cross), float(offset[2]))
