"""Export the lidar-sim animation from a saved field run."""

from dataclasses import asdict
import json
from pathlib import Path
import sys

from .scan_record import read_scan_record


def render_animation(experiment, output, *, kind):
    from .simulator.capture import export_viewer

    config = output / f"{kind}-config.json"
    config.write_text(json.dumps(asdict(experiment), indent=2, allow_nan=False) + "\n")
    print(f"Rendering the lidar-sim {kind}…", flush=True)
    print(export_viewer(experiment, output, kind=kind), flush=True)


def render_replay(output, fixed=None):
    from .simulator.preview import recorded_experiment

    render_animation(recorded_experiment(output, fixed), output, kind="replay")


def main(output):
    fixed = None
    path = output / "motion.csv"
    if path.with_suffix(".scan.json").is_file():
        try:
            fixed = read_scan_record(dict(path=path, csv_source=path.read_text()))
        except (OSError, TypeError, ValueError, KeyError) as error:
            print(f"Saved scan wind context unavailable. {error}", file=sys.stderr, flush=True)
    try:
        render_replay(output, fixed)
    except (ImportError, OSError, RuntimeError, ValueError, TypeError, KeyError) as error:
        sys.exit(f"Simulator replay unavailable. {error}")


if __name__ == "__main__":
    main(Path(sys.argv[1]))
