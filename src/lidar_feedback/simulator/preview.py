"""Build a replayable lidar-sim experiment from a field sweep."""

import csv
import json
from dataclasses import replace
from io import StringIO
import math
from pathlib import Path
from threading import Event
from types import SimpleNamespace

from ..downwind import DownwindScanConfig, wind_targets
from ..scan import WindReading, _downwind, _scan_plane, _scan_positions, _site_geometry
from ..scan_record import read_scan_record
from .config import Experiment, FieldPreview, FixedPlane


def _waypoint_csv(waypoints):
    path = StringIO()
    writer = csv.writer(path, lineterminator="\n")
    writer.writerow(("az", "el", "duration"))
    writer.writerows(waypoints)
    return path.getvalue()


def _absolute_waypoints(rows, frame, delta):
    """Use the field mount's canonical waypoint convention, starting at zero."""
    targets = []
    previous_az, previous_el = 0.0, 0.0
    for row in rows:
        azimuth, elevation = row["azimuth"], row["elevation"]
        if delta:
            azimuth += previous_az
            elevation += previous_el
        previous_az, previous_el = frame.forward(*frame.inverse(azimuth, elevation))
        targets.append((previous_az, previous_el, row["duration_s"]))
    return _waypoint_csv(targets)


def _controller_preview(controller):
    return FieldPreview(period_s=controller.period, timeout_s=controller.timeout,
                        kp=controller.kp, speed_limit_deg_s=controller.speed_limit,
                        deadband_deg=controller.deadband, settle_samples=controller.settle_samples,
                        stop_at_end=True)

def _wind_scene(config, wind, outlet, lidar, duration, preview, bottom=0.0):
    east, north = _downwind(wind) if wind.wind_from_deg is not None else (0.0, 0.0)
    offset_east, offset_north, offset_up = (source - pivot for source, pivot in zip(outlet, lidar))
    # The range-only setup leaves ground height unspecified. Preserve the aiming geometry.
    height = lidar[2] if min(lidar[2], outlet[2], outlet[2] + bottom) > 0 else max(1.5, 1.5 - offset_up, -offset_up - bottom)
    return dict(
        start_pointing="baseline", separation_m=math.hypot(offset_east, offset_north),
        outlet_bearing_deg=math.degrees(math.atan2(offset_east, offset_north)) % 360,
        height_m=height,
        baseline_azimuth_deg=config.baseline_azimuth_deg or 0.0,
        baseline_elevation_deg=config.baseline_elevation_deg or 0.0,
        baseline_roll_deg=config.baseline_roll_deg,
        wind_enu_m_s=(east * wind.speed_m_s, north * wind.speed_m_s, 0.0),
        # Illustrative release for a field preview. Only wind comes from the sensor.
        outlet_velocity_enu_m_s=(0.0, 0.0, 1.0),
        entrainment_s=0.5,
        settling_m_s=0.0,
        diffusivity_m2_s=0.035,
        release_s=duration,
        tail_s=0.0,
        mass_rate_mg_s=1000.0,
        parcels=4000,
        outlet_radius_m=0.05,
        seed=0,
        field_preview=replace(preview, outlet_height_offset_m=offset_up),
    )


def _csv_experiment(path_csv, duration, preview, fixed):
    if fixed is None:
        return Experiment(
            mode="csv", start_pointing="baseline", baseline_azimuth_deg=0.0, path_csv=path_csv,
            separation_m=0.0, wind_enu_m_s=(0.0, 0.0, 0.0), outlet_velocity_enu_m_s=(0.0, 0.0, 0.0),
            release_s=0.0, tail_s=0.0, mass_rate_mg_s=0.0, field_preview=preview,
        )
    config, wind, upwind, outlet_floor = fixed
    outlet, lidar, _ = _site_geometry(config)
    bottom, top = min(config.height_offsets_m), max(config.height_offsets_m)
    scene = _wind_scene(config, wind, outlet, lidar, preview.recorded_until_s or duration, preview, bottom)
    height = scene["height_m"]
    center, normal = _scan_plane(config, wind, outlet, lidar, upwind=upwind)
    east, north = normal
    section_center = (*center[:2], center[2] + (bottom + top) / 2)
    shift = (-lidar[0], -lidar[1], height - lidar[2])
    plane = FixedPlane(
        center=tuple(a + b for a, b in zip(section_center, shift)), normal=(east, north, 0.0),
        path=tuple(tuple(a + b for a, b in zip(point, shift))
                   for point in _scan_positions(config, center, normal)),
        outlet_floor=outlet_floor,
    )
    scene["field_preview"] = replace(scene["field_preview"], fixed_plane=plane)
    return Experiment(mode="csv", path_csv=path_csv, section_m=config.downwind_m,
                      width_m=config.width_m, height_span_m=top - bottom or 1.6, **scene)


def _downwind_experiment(config, wind, durations, preview):
    outlet, lidar, _ = _site_geometry(config)
    duration = sum(durations)
    approach = durations[0] if len(durations) > 1 else 0.0
    preview = replace(preview, traverse_height_m=config.height_m)
    scene = _wind_scene(config, wind, outlet, lidar, preview.recorded_until_s or duration, preview)
    return Experiment(mode="downwind", section_m=(config.near_m + config.far_m) / 2,
                      near_m=config.near_m, far_m=config.far_m,
                      approach_s=approach, traverse_s=duration - approach, **scene)


def field_experiment(motion, controller, frame):
    """Build a forecast using the wind that defines the field sweep."""
    preview = _controller_preview(controller)
    rows = motion["targets"]
    durations = [row["duration_s"] for row in rows]
    if "wind_scan" not in motion:
        path_csv = _absolute_waypoints(rows, frame, motion.get("delta", False))
        return _csv_experiment(path_csv, sum(durations), preview, read_scan_record(motion))

    config = DownwindScanConfig(**motion["wind_scan"])
    with wind_targets(config, durations, Event()) as sweep:
        wind = sweep.latest().reading
    return _downwind_experiment(config, wind, durations, preview)


def _compact_trace(rows):
    if not rows:
        return ()
    by_time = {round(t, 6): (round(a, 6), round(b, 6)) for t, a, b in rows}
    rows = [(t, *by_time[t]) for t in sorted(by_time)]
    # Bound the replay configuration sent to the browser. Raw logs stay intact.
    stride = math.ceil(len(rows) / 1800)
    return (*rows[:-1:stride], rows[-1])


def recorded_experiment(output: Path, fixed=None):
    """Replay the recorded joints and commands on the sweep's monotonic clock."""
    with (output / "logs/sweep.jsonl").open() as log:
        events = [json.loads(line) for line in log]
    if [row["event"] for row in events[:3]] != ["start", "initial", "plan"]:
        raise ValueError("Mount replay requires a saved sweep plan.")
    start, initial, plan = events[:3]
    preview = _controller_preview(SimpleNamespace(**plan["settings"]))
    pitch_sign, yaw_sign = start["frame"]["pitch_sign"], start["frame"]["yaw_sign"]
    state = initial["state"]
    samples = [(0.0, pitch_sign * state["ra_degrees"], -yaw_sign * state["dec_degrees"])]
    began = plan["began_monotonic_s"]
    with (output / "mount-coordinates.jsonl").open() as coordinates:
        for line in coordinates:
            row = json.loads(line)
            t = (row["started_monotonic_s"] + row["finished_monotonic_s"]) / 2 - began
            if t > samples[-1][0]:
                lower, upper = row["joint_offsets_deg"]
                samples.append((t, pitch_sign * lower, -yaw_sign * upper))
    targets, winds = [], []
    segments = plan["segments"]
    duration = segments[-1][0]
    measured = initial.get("measured_azel")
    first_wind = None
    aim_upwind = None
    for row in events[3:]:
        if row["event"] == "feedback" and row["measured_azel"] is not None:
            measured = row["measured_azel"]
        elif row["event"] == "target":
            angles = row["commanded_azel"] or measured
            if angles is not None:
                targets.append((max(0.0, row["issued_at"] - began), *angles))
        elif row["event"] == "wind":
            wind = WindReading(row["speed_m_s"], row["wind_from_deg"])
            if first_wind is None:
                first_wind = wind
            if aim_upwind is None and wind.wind_from_deg is not None:
                aim_upwind = row.get("aim_upwind", False)
            east, north = _downwind(wind) if wind.wind_from_deg is not None else (0.0, 0.0)
            winds.append((max(0.0, row["received_monotonic_s"] - began),
                          east * wind.speed_m_s, north * wind.speed_m_s))
        elif row["event"] == "end" and "monotonic_s" in row:
            duration = min(duration, row["monotonic_s"] - began)
    preview = replace(preview, recorded_until_s=duration, aim_upwind=aim_upwind, mount_samples=_compact_trace(samples),
                      target_samples=_compact_trace(targets), wind_samples=_compact_trace(winds))
    if start.get("wind_scan") is not None:
        config = DownwindScanConfig(**start["wind_scan"])
        durations = [duration for _, _, _, duration in segments]
        return _downwind_experiment(config, first_wind or WindReading(0), durations, preview)
    waypoints = (start["waypoints"] if plan["live_targets"] else
                 ((*target, duration) for _, _, target, duration in segments))
    path = _waypoint_csv(waypoints)
    return _csv_experiment(path, segments[-1][0], preview, fixed)
