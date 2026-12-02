"""Build a replayable lidar-sim experiment from a field sweep."""

import csv
from dataclasses import replace
from io import StringIO
import math
from threading import Event

from ..downwind import DownwindScanConfig, wind_targets
from ..scan import _downwind
from .config import Experiment, FieldPreview


def _absolute_waypoints(rows, frame, delta):
    """Use the field mount's canonical waypoint convention, starting at zero."""
    path = StringIO()
    writer = csv.writer(path, lineterminator="\n")
    writer.writerow(("az", "el", "duration"))
    previous_az, previous_el = 0.0, 0.0
    for row in rows:
        azimuth, elevation = row["azimuth"], row["elevation"]
        if delta:
            azimuth += previous_az
            elevation += previous_el
        previous_az, previous_el = frame.forward(*frame.inverse(azimuth, elevation))
        writer.writerow((previous_az, previous_el, row["duration_s"]))
    return path.getvalue()


def field_experiment(motion, controller, frame):
    """Capture one fresh wind reading and use the full simulator for the replay."""
    preview = FieldPreview(period_s=controller.period, timeout_s=controller.timeout,
                           kp=controller.kp, speed_limit_deg_s=controller.speed_limit,
                           deadband_deg=controller.deadband, settle_samples=controller.settle_samples)
    rows = motion["targets"]
    if "wind_scan" not in motion:
        return Experiment(
            mode="csv", start_pointing="baseline", baseline_azimuth_deg=0.0,
            path_csv=_absolute_waypoints(rows, frame, motion.get("delta", False)),
            separation_m=0.0, height_m=1.5, wind_enu_m_s=(0.0, 0.0, 0.0),
            outlet_velocity_enu_m_s=(0.0, 0.0, 0.0),
            release_s=0.0, tail_s=0.0, mass_rate_mg_s=0.0,
            field_preview=preview,
        )

    config = DownwindScanConfig(**motion["wind_scan"])
    durations = [row["duration_s"] for row in rows]
    with wind_targets(config, durations, Event()) as sweep:
        wind = sweep.latest().reading
    east, north = _downwind(wind)
    offset_east, offset_north, offset_up = (source - lidar for source, lidar in zip(sweep.outlet, sweep.lidar))
    horizontal = math.hypot(offset_east, offset_north)
    # The range-only setup leaves ground height unspecified. Preserve the aiming geometry.
    height = sweep.lidar[2] if min(sweep.lidar[2], sweep.outlet[2]) > 0 else max(1.5, 1.5 - offset_up)
    return Experiment(
        mode="downwind", start_pointing="baseline",
        separation_m=horizontal,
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
        release_s=sweep.approach_s + sweep.sweep_s,
        tail_s=0.0,
        mass_rate_mg_s=1000.0,
        parcels=4000,
        outlet_radius_m=0.05,
        seed=0,
        section_m=(config.near_m + config.far_m) / 2,
        near_m=config.near_m, far_m=config.far_m,
        approach_s=sweep.approach_s, traverse_s=sweep.sweep_s,
        field_preview=replace(preview, outlet_height_offset_m=offset_up),
    )
