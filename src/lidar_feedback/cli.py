"""Generate an astromount sweep CSV from a single wind reading."""

from __future__ import annotations

import argparse
import csv
import json
import sys
from pathlib import Path

from .scan import ScanConfig, WindReading, plan_scan
from .thies import read_thies_wind


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("config", type=Path, help="scan geometry and timing JSON file")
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
        config = ScanConfig(**json.loads(args.config.read_text(encoding="utf-8")))
        if args.wind_port:
            wind = read_thies_wind(args.wind_reader, args.wind_port, args.wind_baud, args.wind_north_deg)
            reference = "true" if config.outlet_range_m is None else "relative to the zero beam heading"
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
    except (OSError, OverflowError, TypeError, ValueError) as error:
        parser.exit(2, f"{parser.prog}: {error}\n")

    writer = csv.writer(sys.stdout, lineterminator="\n")
    writer.writerow(("az", "el", "duration"))
    writer.writerows((point.azimuth_deg, point.elevation_deg, point.duration_s) for point in waypoints)
    return 0
