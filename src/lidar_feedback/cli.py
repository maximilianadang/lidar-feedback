"""Generate an astromount sweep CSV from a single wind reading."""

from __future__ import annotations

import argparse
import csv
import json
import sys
from pathlib import Path
from tempfile import TemporaryDirectory

from .scan import SCAN_PATTERNS, ScanConfig, WindReading, _aim_upwind, _site_geometry, plan_scan
from .scan_record import scan_record, scan_record_path
from .thies import read_thies_wind


def _write_waypoints(stream, waypoints):
    writer = csv.writer(stream, lineterminator="\n")
    writer.writerow(("az", "el", "duration"))
    writer.writerows((point.azimuth_deg, point.elevation_deg, point.duration_s) for point in waypoints)


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("config", type=Path, help="scan geometry and timing JSON file")
    parser.add_argument("--pattern", choices=SCAN_PATTERNS, help="override the scan pattern (default: bowtie)")
    parser.add_argument("--outlet-range-m", type=float, help="override the slant range from the LiDAR to the outlet")
    parser.add_argument("--downwind-m", type=float, help="override distance from the outlet along the scan direction")
    parser.add_argument("--width-m", type=float, help="override the full horizontal width of the scan in meters")
    parser.add_argument("--output", type=Path, help="save the waypoint CSV at this path (default: stdout)")
    wind_source = parser.add_mutually_exclusive_group()
    wind_source.add_argument(
        "--wind", default="-", help="wind reading JSON file or - for one line on stdin"
    )
    wind_source.add_argument("--wind-port", help="serial device for a Thies anemometer")
    parser.add_argument("--wind-baud", type=int, default=9600, help="Thies serial baud rate")
    parser.add_argument(
        "--wind-north-deg", type=float, default=0.0,
        help="clockwise bearing of the Thies north mark from the zero beam heading or surveyed true north",
    )
    parser.add_argument(
        "--wind-reader", type=Path, default=Path(".deps/data_stream/thies3d_reader.py"),
        help="path to data_stream’s thies3d_reader.py",
    )
    args = parser.parse_args(argv)

    try:
        values = json.loads(args.config.read_text(encoding="utf-8"))
        if not isinstance(values, dict):
            raise TypeError("scan configuration must be a JSON object")
        for name in ("pattern", "outlet_range_m", "downwind_m", "width_m"):
            override = getattr(args, name)
            if override is not None:
                values[name] = override
        config = ScanConfig(**values)
        if args.wind_port:
            wind = read_thies_wind(args.wind_reader, args.wind_port, args.wind_baud, args.wind_north_deg)
            reference = "true" if config.outlet_range_m is None else "relative to the zero beam heading"
            if wind.wind_from_deg is not None:
                print(f"Wind {wind.speed_m_s:g} m/s from {wind.wind_from_deg:g}° {reference}", file=sys.stderr)
        else:
            reading = (
                sys.stdin.readline()
                if args.wind == "-"
                else Path(args.wind).read_text(encoding="utf-8")
            )
            if not reading.strip():
                raise ValueError("no wind reading received")
            wind = WindReading(**json.loads(reading))
        waypoints = plan_scan(config, wind)
        outlet, lidar, _ = _site_geometry(config)
        if _aim_upwind(wind, outlet, lidar):
            print("Wind points toward the LiDAR. Aiming at the upwind mirror.", file=sys.stderr)
        if args.output is None:
            _write_waypoints(sys.stdout, waypoints)
        else:
            directory = args.output.parent.resolve()
            directory.mkdir(parents=True, exist_ok=True)
            with TemporaryDirectory(dir=directory) as staging:
                temporary = Path(staging) / "waypoints.csv"
                with temporary.open("w", encoding="utf-8", newline="") as stream:
                    _write_waypoints(stream, waypoints)
                record = scan_record(config, wind, temporary.read_text())
                sidecar = scan_record_path(temporary)
                sidecar.write_text(json.dumps(record, indent=2, allow_nan=False) + "\n")
                sidecar.replace(scan_record_path(args.output))
                temporary.replace(args.output)
            print(f"Saved {args.output}", file=sys.stderr)
    except (OSError, OverflowError, TypeError, ValueError) as error:
        parser.exit(2, f"{parser.prog}: {error}\n")

    return 0
