"""Keep the measured wind and site geometry paired with a waypoint CSV."""

import json
from dataclasses import asdict
from hashlib import sha256
from pathlib import Path
from typing import NamedTuple

from .scan import ScanConfig, WindReading, _fixed_plan, _lift_scan, _scan_plane, _scan_positions, _site_geometry


class SavedScan(NamedTuple):
    config: ScanConfig
    wind: WindReading
    aim_upwind: bool
    outlet_floor: bool


def scan_record_path(csv_path):
    return Path(csv_path).with_suffix(".scan.json")


def scan_record(config, wind, csv_source, *, aim_upwind=None):
    if aim_upwind is None:
        aim_upwind = _fixed_plan(config, wind).aim_upwind
    return dict(geometry=asdict(_lift_scan(config)), wind=asdict(wind),
                aim_upwind=aim_upwind, outlet_floor=True,
                csv_sha256=sha256(csv_source.encode()).hexdigest())


def read_scan_record(motion):
    if "path" not in motion or "wind_scan" in motion or motion.get("delta"):
        return None
    try:
        record = json.loads(scan_record_path(motion["path"]).read_text())
    except FileNotFoundError:
        return None
    if record["csv_sha256"] != sha256(motion["csv_source"].encode()).hexdigest():
        return None
    return SavedScan(ScanConfig(**record["geometry"]), WindReading(**record["wind"]),
                     record.get("aim_upwind", False), record.get("outlet_floor", False))


def fixed_scan_geometry(motion):
    """Recover the surveyed points for a generated CSV before it can command hardware."""
    saved = read_scan_record(motion)
    if saved is None:
        raise ValueError("Fixed scans require the matching .scan.json geometry. Regenerate the scan CSV before moving the mount.")
    if min(saved.config.height_offsets_m) < 0:
        raise ValueError("This scan CSV aims below the outlet. Regenerate it before moving the mount.")
    outlet, lidar, axes = _site_geometry(saved.config)
    center, normal = _scan_plane(saved.config, saved.wind, outlet, lidar, upwind=saved.aim_upwind)
    return dict(outlet=outlet, lidar=lidar, axes=axes, points=list(_scan_positions(saved.config, center, normal)))
