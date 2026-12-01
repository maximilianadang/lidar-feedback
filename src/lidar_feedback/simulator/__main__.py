"""Run the local browser instrument or save an experiment directly to disk."""

import argparse
import json
from pathlib import Path

def add_laser_arguments(parser, *, multiple_rates=False):
    parser.add_argument("--pulse-rate-mhz", type=int, choices=(1, 10),
                        nargs="+" if multiple_rates else None, help="laser repetition rate in MHz")
    parser.add_argument("--pulse-width-ns", type=float, help="optical pulse intensity FWHM in ns")


def laser_overrides(rate_mhz, width_ns):
    values = {}
    if rate_mhz is not None:
        values["pulse_rate_hz"] = rate_mhz * 1_000_000
    if width_ns is not None:
        values["pulse_width_ns"] = width_ns
    return values


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", type=Path, help="experiment parameters in JSON")
    parser.add_argument("--path", type=Path, help="use a lidarmove az,el,duration CSV as the scan")
    parser.add_argument("--estimator", metavar="NAME", help="use one plume estimator for the entire run")
    parser.add_argument("--scan-policy", metavar="NAME", help="use one follow policy for the entire run")
    parser.add_argument("--measurement-source", metavar="SOURCE",
                        help="range signal for tracking and the waterfall (concentration or photons)")
    parser.add_argument("--slew-limit", action=argparse.BooleanOptionalAction, default=None,
                        help="apply the mount's 3°/s per-joint rate ceiling")
    add_laser_arguments(parser)
    parser.add_argument(
        "--headless", action="store_true", help="run to completion and write plots and data"
    )
    parser.add_argument("--port", type=int, default=8787, help="loopback browser port")
    parser.add_argument(
        "--output", type=Path, default=Path("simulation-runs"), help="parent folder for completed runs"
    )
    args = parser.parse_args(argv)
    try:
        from .config import Experiment
        from .model import Simulation
        from .results import save_run
        from .server import run_name, serve

        values = json.loads(args.config.read_text()) if args.config else {}
        if not isinstance(values, dict):
            raise TypeError("Experiment configuration must be a JSON object.")
        if (
            args.config
            and args.config.name == "config.json"
            and args.config.with_name("summary.json").is_file()
        ):
            # Earlier archived runs used the 1 MHz acquisition profile.
            values.setdefault("pulse_rate_hz", 1_000_000)
            if values.get("mode") in ("raster", "downwind", "csv"):
                values.setdefault("start_pointing", "baseline")
        values.update(laser_overrides(args.pulse_rate_mhz, args.pulse_width_ns))
        if args.slew_limit is not None:
            values["slew_limit"] = args.slew_limit
        if args.measurement_source is not None:
            values["measurement_source"] = args.measurement_source
        if args.estimator is not None:
            values.update(estimator=args.estimator, estimator_switches=())
        if args.path:
            values.update(mode="csv", path_csv=args.path.read_text(), estimator_switches=(),
                          scan_policy="centroid", scan_policy_switches=())
        if args.scan_policy is not None:
            values.update(scan_policy=args.scan_policy, scan_policy_switches=())
        cfg = Experiment(**values)
        if args.headless:
            sim = Simulation(cfg)
            while not sim.done:
                sim.advance()
            path = save_run(sim, args.output.resolve() / run_name())
            print(f"{sim.t:.1f} s · {sim.mount_state} · {len(sim.samples)} samples\n{path}")
        else:
            serve(cfg, args.output.resolve(), args.port)
    except ModuleNotFoundError as exc:
        if exc.name not in {"matplotlib", "numpy"}:
            raise
        parser.exit(2, "Install the simulator dependencies with python -m pip install -e '.[sim]'.\n")
    except (TypeError, ValueError, OSError, OverflowError) as exc:
        parser.exit(2, f"{parser.prog}: {exc}\n")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
