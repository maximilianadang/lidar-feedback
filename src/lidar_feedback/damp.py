"""Run the field mount controller and wind sampler without a LiDAR session."""

import json
import signal
from contextlib import ExitStack, contextmanager
from dataclasses import asdict
from datetime import datetime, timezone
from shutil import copyfile
from threading import Event

from .downwind import DownwindScanConfig, wind_targets
from .scan import FixedSweep


@contextmanager
def _cancel_on_signal():
    stop = Event()

    def cancel(signum, frame):
        stop.set()

    previous = {sig: signal.signal(sig, cancel) for sig in (signal.SIGINT, signal.SIGTERM)}
    try:
        yield stop
    finally:
        for sig, handler in previous.items():
            signal.signal(sig, handler)


def _sweep_mount(out, settings, controller_settings, reference, frame, directions):
    from astromount import Mount
    from astromount_control import Controller
    from astromount_logging import sweep_log
    from astromount_trajectory import sweep
    from mount_recording import read_sample

    motion = settings["motion"]
    port = settings["mount"]["port"]
    waypoints = [(row["azimuth"], row["elevation"], row["duration_s"]) for row in motion["targets"]]
    delta = motion.get("delta", False)
    wind = DownwindScanConfig(**motion["wind_scan"]) if "wind_scan" in motion else None
    metadata = dict(mode="damp", waypoints=waypoints, delta=delta, settings=asdict(controller_settings),
                    frame=asdict(frame), reference=asdict(reference), positive_directions=directions,
                    port=port, wind_scan=motion.get("wind_scan"))

    with _cancel_on_signal() as cancel, sweep_log(metadata, out / "logs/sweep.jsonl") as log, ExitStack() as inputs:
        try:
            target_at = None
            if wind:
                durations = [duration for _, _, duration in waypoints]
                target_at = inputs.enter_context(wind_targets(wind, durations, cancel, log))
            elif "fixed_scan" in motion:
                target_at = FixedSweep(durations=[duration for _, _, duration in waypoints], **motion["fixed_scan"])
            if cancel.is_set():
                raise InterruptedError("Damp run canceled before motion.")

            coordinates = inputs.enter_context((out / "mount-coordinates.jsonl").open("w"))

            class LoggedMount(Mount):
                previous = (0.0, 0.0)

                def joint_sample(self):
                    row = read_sample(super().joint_sample, reference, frame, self.previous)
                    self.previous = row["joint_offsets_deg"]
                    print(json.dumps(row, allow_nan=False), file=coordinates, flush=True)
                    return row["hour_angle_deg"], row["declination_deg"], row["status"]

            with LoggedMount(port, timeout=.3) as mount:
                control = Controller(mount, reference, positive_directions=directions, settings=controller_settings)
                sweep(control, frame, waypoints, delta=delta, log=log, cancel=cancel,
                      target_at=target_at, stop_at_end=True)
            if cancel.is_set():
                raise KeyboardInterrupt
        except InterruptedError as error:
            if cancel.is_set():
                raise KeyboardInterrupt from error
            raise


def run_damp_sweep(out, settings, controller_settings, reference, frame, directions):
    summary = dict(mode="damp", status="running", started_at_utc=datetime.now(timezone.utc).isoformat())

    def write_summary():
        temporary = out / "summary.tmp"
        temporary.write_text(json.dumps(summary, indent=2, allow_nan=False) + "\n")
        temporary.replace(out / "summary.json")

    write_summary()
    try:
        motion = settings["motion"]
        (out / "motion.csv").write_text(motion["csv_source"])
        copyfile(settings["mount"]["baseline"], out / "mount-baseline.json")
        copyfile(motion["polarity"], out / "mount-polarity.json")
        _sweep_mount(out, settings, controller_settings, reference, frame, directions)
    except BaseException as error:
        summary["status"] = "interrupted" if isinstance(error, KeyboardInterrupt) else "failed"
        summary["error"] = str(error) or type(error).__name__
        raise
    else:
        summary["status"] = "completed"
    finally:
        summary["finished_at_utc"] = datetime.now(timezone.utc).isoformat()
        write_summary()
        coordinates = out / "mount-coordinates.jsonl"
        if coordinates.is_file() and coordinates.stat().st_size:
            try:
                from plotting import generate_plots

                generate_plots(out, script="plot_motion.py")
            except Exception as error:
                summary["motion_plot_error"] = str(error)
                write_summary()
                print(f"Motion plot unavailable. {error}", flush=True)
