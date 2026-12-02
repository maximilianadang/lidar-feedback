"""One fixed-step experiment shared by the browser and headless entry points."""

import math
from dataclasses import asdict, dataclass

import numpy as np

from .breadth import CrosswindTransect
from .config import GATE_M, Experiment
from .measurement import BeamSensor
from .mount import (
    PERIOD,
    SETTLE_SAMPLES,
    SETTLE_TIMEOUT,
    Mount,
    Scan,
    body_ray,
    pointing,
)
from .observation import Observation
from .plume import Plume
from .policies import POLICIES
from .tracking import make_tracker


@dataclass(frozen=True)
class Sample:
    time_s: float
    target_az_deg: float
    target_el_deg: float
    actual_az_deg: float
    actual_el_deg: float
    angular_error_deg: float
    lower_deg: float
    upper_deg: float
    lower_rate_deg_s: float
    upper_rate_deg_s: float
    lower_command_deg_s: float
    upper_command_deg_s: float
    section_range_m: float | None
    crosswind_m: float | None
    height_offset_m: float | None
    section_mg_m3: float | None
    emitted_mg: float
    airborne_mg: float
    deposited_mg: float
    mount_state: str
    section_east_m: float
    section_north_m: float
    section_up_m: float
    centroid_east_m: float | None
    centroid_north_m: float | None
    centroid_up_m: float | None
    centroid_miss_m: float | None
    return_range_m: float | None
    section_apparent_range_m: float | None
    estimator: str | None
    centroid_beam_sigma_m: float | None
    scan_policy: str | None
    scheduled_crosswind_offset_m: float | None
    crosswind_fwhm_m: float | None
    particle_crosswind_fwhm_m: float | None
    transect_coverage: float | None


class Simulation:
    def __init__(self, cfg: Experiment):
        self.cfg = cfg
        preview = cfg.field_preview
        self.period = preview.period_s if preview else PERIOD
        self.settle_timeout = preview.timeout_s if preview else SETTLE_TIMEOUT
        self.settle_samples = preview.settle_samples if preview else SETTLE_SAMPLES
        self.scan = Scan(cfg)
        self.stop_at_end = cfg.mode == "bowtie" or bool(preview and preview.stop_at_end and not self.scan.track)
        self.obs = Observation(cfg, self.scan)
        self.sensor = BeamSensor(self.obs)
        self.transect = CrosswindTransect(self.obs) if self.scan.track else None
        settle = 0 if self.scan.track or self.stop_at_end else self.settle_timeout
        horizon = max(self.scan.duration + settle, cfg.release_s + cfg.tail_s)
        history_bytes = horizon / self.period * len(self.obs.ranges) * self.sensor.history_bytes_per_gate
        if horizon > 1800 or history_bytes > 100_000_000:
            raise ValueError(
                "Run exceeds the simulator's 30-minute or 100 MB range-history budget."
            )
        controller = dict(kp=preview.kp, deadband=preview.deadband_deg,
                          speed_limit=preview.speed_limit_deg_s) if preview else {}
        self.mount = Mount(cfg.motor_tau_s, slew_limit=cfg.slew_limit, solve=self.scan.solve, **controller)
        self.mount.joints[:] = self.scan.solve(*self.scan.origin)
        self.mount_samples = None
        if preview and preview.mount_samples:
            self.mount_samples = np.array(preview.mount_samples)
        if self.mount_samples is not None:
            self.mount.joints[:] = self.mount_samples[0, 1:]
        self.plume = Plume(cfg)
        self.tick = 0
        self._time_s = 0.0
        self.target = self.scan.origin
        self.mount_end = None
        self.mount_state = "tracking"
        self.samples = []
        self.profiles = []
        self.covariances = []
        self.estimator_switches = []
        self.scan_policy_switches = []
        self._switch_schedule = {}
        for schedule, apply in ((cfg.estimator_switches, self.set_estimator),
                                (cfg.scan_policy_switches, self.set_scan_policy)):
            for tick, name in schedule:
                if tick * self.period + 1e-9 >= self.scan.duration:
                    raise ValueError("Live switches must precede the final sample.")
                self._switch_schedule.setdefault(tick, []).append((apply, name))
        self._observe(0.0)

    @property
    def t(self):
        return self._time_s

    @property
    def done(self):
        return self.mount_end is not None and self.t + 1e-9 >= self.cfg.release_s + self.cfg.tail_s

    def advance(self):
        if self.done:
            return
        t0 = self.t
        self.tick += 1
        dt = self.period
        self._time_s = self.tick * self.period
        if self.stop_at_end:
            if self.mount_end is None:
                self._time_s = min(self._time_s, self.scan.duration)
                dt = self._time_s - t0
            else:
                self._time_s = t0 + dt
        self.plume.advance(t0, self.t)
        if self.mount_samples is None:
            self.mount.advance(dt)
        else:
            times, *axes = self.mount_samples.T
            joints = np.array([np.interp(self.t, times, angles) for angles in axes])
            self.mount.rates[:] = (joints - self.mount.joints) / dt
            self.mount.joints[:] = joints
        self._observe(dt)

    def set_estimator(self, name):
        """Hand off the current estimate between samples without stepping the plant."""
        previous = self.scan.track
        if previous is None:
            raise ValueError("Estimator switching requires Follow plume mode.")
        if name == previous.name:
            return
        if self.done:
            raise ValueError("This experiment has finished.")
        tracker = make_tracker(self.cfg, name)
        tracker.initialize_at(self.t, previous.position(self.t).copy())
        self.scan.track = tracker
        self.estimator_switches.append((self.tick, name))

    def set_scan_policy(self, name):
        if self.scan.track is None or name not in POLICIES:
            raise ValueError("Select a valid scan policy in Follow plume mode.")
        if name == self.scan.policy:
            return
        if self.done:
            raise ValueError("This experiment has finished.")
        self.scan.policy = name
        self.scan.policy_start_s = self.t
        self.transect.reset()
        self.scan_policy_switches.append((self.tick, name))

    @property
    def centroid_covariance(self):
        track = self.scan.track
        return track.covariance if track and self.cfg.has_release else None

    def _command(self, actual):
        if self.mount_end is not None:
            return
        if self.stop_at_end and self.t >= self.scan.duration:
            self.mount_end = self.t
            self.mount_state = "duration elapsed"
            self.mount.command[:] = 0.0
            self.mount.rates[:] = 0.0
            return
        target = self.scan.target(self.t)
        final = self.t + 1e-9 >= self.scan.duration
        if self.scan.track:
            self.target = target if target is not None else pointing(actual)
            if target is None:
                self.mount_state = "outside workspace"
            elif final:
                self.mount_state = "track complete"
            elif self.tick == 0 or not self.cfg.has_release:
                self.mount_state = "at outlet"
            elif self.scan.track.return_range is None:
                self.mount_state = "predicting"
            else:
                self.mount_state = "following"
            if final:
                self.mount_end = self.t
            if final or target is None:
                self.mount.command[:] = 0.0
            else:
                self.mount.update_command(target, False)
            return
        self.target = target
        self.mount.update_command(target, final)
        if final:
            self.mount_state = "settling"
            if self.mount.settled_ticks >= self.settle_samples:
                self.mount_state = "settled"
            elif self.t + 1e-9 >= self.scan.duration + self.settle_timeout:
                self.mount_state = "timed out"
            if self.mount_state != "settling":
                self.mount_end = self.t
                self.mount.command[:] = 0.0

    def _observe(self, dt):
        actual = body_ray(*self.mount.joints)
        self.ray = actual @ self.scan.axes
        airborne = self.plume.airborne
        mass = self.plume.mass_mg
        self.reading = self.sensor.read(airborne, mass, self.ray, dt)
        track = self.scan.track
        if track:
            track.correct(self.t, dt, self.scan.lidar, self.ray, self.obs.ranges,
                          self.reading.weights, threshold=self.sensor.threshold)
            self.scan.center = track.position(self.t)
        self._command(actual)
        self._record_sample(actual, airborne, mass, dt)
        for apply, name in self._switch_schedule.pop(self.tick, ()):
            apply(name)

    def _record_sample(self, actual, airborne, mass, dt):
        """Score the issued command and append diagnostics after closing the feedback loop."""
        track = self.scan.track
        profile = self.reading.concentration_mg_m3
        goal = actual if self.mount_state == "outside workspace" else body_ray(*self.scan.solve(*self.target))
        self.goal_ray = goal @ self.scan.axes
        self.hit = self.scan.intersection(self.ray)
        self.goal_hit = self.scan.intersection(self.goal_ray)
        value = self.obs.record_section(airborne, mass, self.hit, dt, profile)
        self.profiles.append(profile)
        error = math.degrees(math.atan2(np.linalg.norm(np.cross(actual, goal)), actual @ goal))
        width = coverage = reference_width = None
        if track and self.cfg.has_release and dt > 0:
            width, coverage = self.transect.observe(self.t, self.ray, self.reading.weights,
                                                   threshold=self.sensor.threshold)
        # Independent evaluation after the command is issued. All parcels have equal mass.
        centroid = (None, None, None)
        miss = None
        if len(airborne):
            centroid = airborne.mean(axis=0)
            delta = centroid - self.scan.lidar
            miss = float(np.linalg.norm(delta - max(0.0, delta @ self.ray) * self.ray))
            if self.transect:
                reference_width = self.transect.reference_width(airborne, centroid, mass)
        covariance = self.centroid_covariance
        self.covariances.append(np.full((3, 3), np.nan) if covariance is None else covariance.copy())
        self.samples.append(
            Sample(
                self.t,
                *self.target,
                *pointing(actual),
                error,
                *self.mount.joints,
                *self.mount.rates,
                *self.mount.command,
                *(self.hit or (None, None, None)),
                value,
                mass * self.plume.emitted,
                mass * len(airborne),
                mass * self.plume.deposited,
                self.mount_state,
                *self.scan.center,
                *centroid,
                miss,
                track.return_range if track else None,
                self.hit[0] % self.cfg.unambiguous_range_m if self.hit is not None else None,
                estimator=track.name if track else None,
                centroid_beam_sigma_m=(
                    math.sqrt(max(0.0, self.ray @ covariance @ self.ray)) if covariance is not None else None
                ),
                scan_policy=self.scan.policy,
                scheduled_crosswind_offset_m=self.scan.flank_offset(self.t) if track else None,
                crosswind_fwhm_m=width,
                particle_crosswind_fwhm_m=reference_width,
                transect_coverage=coverage,
            )
        )

    def metadata(self):
        scan, obs = self.scan, self.obs
        display_range = max(
            5,
            np.linalg.norm(scan.source - scan.lidar) + 3,
            np.linalg.norm(scan.center - scan.lidar) + self.cfg.width_m,
            max((np.linalg.norm(np.asarray(p) - scan.lidar) for p in scan.path), default=0)
            + self.cfg.width_m,
        )
        return {
            "config": asdict(self.cfg),
            "source": scan.source.tolist(),
            "lidar": scan.lidar.tolist(),
            "center": (scan.source if scan.track else scan.center).tolist(),
            "cross": scan.cross.tolist(),
            "normal": scan.normal.tolist(),
            "axes": scan.axes.tolist(),
            "path": scan.path,
            "duration": self.scan.duration,
            "period": self.period,
            "stop_at_end": self.stop_at_end,
            "profile_axis_label": self.sensor.axis_label,
            "extent": [obs.x_edges[0], obs.x_edges[-1], obs.z_edges[0], obs.z_edges[-1]],
            "gate_m": GATE_M,
            "unambiguous_range_m": self.cfg.unambiguous_range_m,
            "recorded_range_m": obs.recorded_range_m,
            "display_range_m": min(display_range, obs.recorded_range_m),
        }

    def frame(self):
        airborne = self.plume.airborne
        stride = max(1, math.ceil(len(airborne) / 2000))
        covariance = self.centroid_covariance
        return {
            "tick": self.tick,
            "done": self.done,
            "sample": asdict(self.samples[-1]),
            "active_estimator": self.scan.track.name if self.scan.track else None,
            "active_scan_policy": self.scan.policy,
            "sampled_transect": (
                self.transect.recent(self.t).tolist()
                if self.scan.policy and POLICIES[self.scan.policy].crosswind_offset else None
            ),
            "centroid_sigma_enu_m": np.sqrt(covariance.diagonal()).tolist() if covariance is not None else None,
            "particles": airborne[::stride].round(3).tolist(),
            "airborne": len(airborne),
            "ray": self.ray.tolist(),
            "goal_ray": self.goal_ray.tolist(),
            "hit": self.hit,
            "goal_hit": self.goal_hit,
            "replay_wind_enu_m_s": (
                [*self.plume.wind[:2].tolist(), 0.0] if self.plume.wind_samples is not None else None
            ),
            "section_center": self.scan.center.tolist(),
            "downwind_m": float((self.scan.center - self.scan.source) @ self.scan.downwind),
            "slab": self.obs.slab.round(4).tolist(),
            "profile": self.reading.displayed.tolist(),
        }
