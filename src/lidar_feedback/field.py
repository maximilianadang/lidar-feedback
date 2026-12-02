"""Run a field sweep, a mount-only sweep, or a simulated preview."""

import json
from pathlib import Path
import subprocess
import sys


LIDARMEASURE = Path(__file__).resolve().parents[3] / "lidarmeasure"
PATH_OPTIONS = {"--settings", "--path", "--baseline", "--polarity", "--wind-scan"}


def _absolute_paths(args):
    """The acquisition launcher changes to its own checkout before parsing paths."""
    resolved = []
    expecting_path = False
    for arg in args:
        if expecting_path and not arg.startswith("--"):
            resolved.append(str(Path(arg).resolve()))
            expecting_path = False
            continue
        expecting_path = False
        option, separator, value = arg.partition("=")
        if option in PATH_OPTIONS:
            if separator:
                arg = f"{option}={Path(value).resolve()}" if value else arg
            else:
                expecting_path = True
        resolved.append(arg)
    return resolved


def _mount_configuration(settings):
    from astromount_config import FRAME
    from astromount_control import Reference, Settings
    from astromount_sequence import MOTION_FIELDS

    motion = settings["motion"]
    controller = Settings(**{name: motion[name] for name in MOTION_FIELDS})
    reference = Reference.from_baseline(settings["mount"]["baseline"])
    directions = json.loads(Path(motion["polarity"]).read_text())["positive_directions"]
    if len(directions) != 2 or directions[0] not in ("east", "west") or directions[1] not in ("north", "south"):
        raise ValueError("Provide calibrated positive directions for both mount joints.")
    return controller, reference, FRAME, directions


def _dry_run(args):
    from capture_config import load_settings
    from run_paths import create_run

    if "--help" in args or "-h" in args:
        print("--dry-run exports the lidar-sim animation and exits. A live wind scan reads one anemometer sample.\n"
              "--damp-run moves the mount without LiDAR acquisition and exports a replay when it ends.")
    settings, profile = load_settings("measurement", args, moving=True)
    if "window_ms" not in profile:
        raise ValueError("Motion requires streaming acquisition.")
    if not settings["mount"].get("enabled", False):
        raise ValueError("Motion requires mount logging enabled.")

    from .replay import render_animation
    from .simulator.preview import field_experiment

    controller, _, frame, _ = _mount_configuration(settings)
    experiment = field_experiment(settings["motion"], controller, frame)
    output = create_run(Path(settings["output_dir"]), "measurement-preview")
    render_animation(experiment, output, kind="preview")
    return 0


def _damp_run(args):
    from capture_config import load_settings
    from run_paths import create_run

    from .damp import run_damp_sweep
    from .replay import render_replay
    from .scan_record import read_scan_record

    settings, _ = load_settings("measurement", ["--forward-fixed-scan", *args], moving=True)
    if not settings.get("motion"):
        raise ValueError("A damp run requires motion settings.")
    controller, reference, frame, directions = _mount_configuration(settings)
    try:
        fixed = read_scan_record(settings["motion"])
    except (OSError, TypeError, ValueError, KeyError) as error:
        print(f"Scan wind context unavailable. {error}", flush=True)
        fixed = None
    output = create_run(Path(settings["output_dir"]), "measurement-damp")
    print(f"Damp run output: {output}", flush=True)
    status = 0
    try:
        run_damp_sweep(output, settings, controller, reference, frame, directions)
    except KeyboardInterrupt:
        status = 130
        if not (output / "mount-coordinates.jsonl").is_file():
            return status
    try:
        render_replay(output, fixed)
    except (ImportError, OSError, RuntimeError, ValueError, TypeError, KeyError) as error:
        print(f"Damp run saved. Simulator replay unavailable. {error}", file=sys.stderr, flush=True)
    return status


def main(argv=None):
    args = list(sys.argv[1:] if argv is None else argv)
    try:
        if not (LIDARMEASURE / "lidarmove.py").is_file():
            raise ValueError(f"Expected the lidarmeasure checkout at {LIDARMEASURE}.")
        dry = "--dry-run" in args
        damp = "--damp-run" in args
        help_requested = "--help" in args or "-h" in args
        if dry and damp:
            raise ValueError("Choose either --dry-run or --damp-run.")
        if not (dry or damp or help_requested):
            command = [str(LIDARMEASURE / "run-python"), "lidarmove.py", "--stop-at-end",
                       "--save-scan-replay", "--forward-fixed-scan", *_absolute_paths(args)]
            with subprocess.Popen(command) as process:
                try:
                    return process.wait()
                except KeyboardInterrupt:
                    # The foreground acquisition also receives Ctrl+C and drains its buffers.
                    return process.wait()
        sys.path.insert(0, str(LIDARMEASURE))
        if damp:
            args = [arg for arg in args if arg != "--damp-run"]
            if not help_requested:
                return _damp_run(args)
        return _dry_run(args)
    except KeyboardInterrupt:
        return 130
    except ModuleNotFoundError as error:
        if error.name not in {"numpy", "matplotlib", "PIL", "serial"}:
            raise
        print("lidar-sweep: Install the preview dependencies with python -m pip install -e '.[field]'.",
              file=sys.stderr)
    except (OSError, ValueError, RuntimeError, TypeError, KeyError) as error:
        print(f"lidar-sweep: {error}", file=sys.stderr)
    return 2


if __name__ == "__main__":
    raise SystemExit(main())
