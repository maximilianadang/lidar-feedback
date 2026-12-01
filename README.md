# Wind-aligned LiDAR sweeps

Run the examples from the `lidar-feedback` checkout on the LiDAR host.

## Set a new shared zero

Reuse the saved zero if it already points at the outlet. To capture a new one,
restore the calibrated mechanical zero with tracking off, the upper axis
vertical, and the beam aimed at the outlet. The command reads the current pose
and prints the saved filename.

```bash
(cd ../astromount && .venv/bin/python zero_mount.py "baseline-$(date +%Y%m%d-%H%M%S).json")
```

To activate the new zero, set `baseline` in `../astromount/config.json` to the saved filename. For stationary recording, also set `mount.baseline` in `../lidarmeasure/lidar-settings.json`.

## Install the field and simulator commands

```bash
python3 -m venv .venv
```

```bash
.venv/bin/python -m pip install -e '.[field]'
```

## Live near-to-far scan

In [`examples/downwind-range.json`](examples/downwind-range.json), set `outlet_range_m` (slant range to the outlet), `far_m` (horizontal sweep length from the outlet), and `wind_port`. The target stays at outlet height and the scan line pivots with the wind.

`--dry-run` starts the simulated mount at zero and holds one fresh wind reading. Preview dust leaves the outlet straight up and then drifts along the measured wind. A temporary headless renderer saves `scan-preview.gif`, replay settings, and plots under `output/` by default, then exits. SSH export uses Firefox or Zen with Xvfb on the LiDAR host.

**Preview the live scan with the configured timing.**

```bash
.venv/bin/lidar-sweep --wind-scan examples/downwind-range.json --dry-run
```

**Create a timing CSV for 15 m in 30 seconds (0.5 m/s).**

```bash
printf 'az,el,duration\n0,0,30\n' > /tmp/lidar-wind-timing.csv
```

**Add `--path` to use the 30-second timing.**

```bash
.venv/bin/lidar-sweep --wind-scan examples/downwind-range.json --path /tmp/lidar-wind-timing.csv --dry-run
```

**Add `--speed-limit 1` to cap each joint at 1°/s.**

```bash
.venv/bin/lidar-sweep --wind-scan examples/downwind-range.json --path /tmp/lidar-wind-timing.csv --speed-limit 1 --dry-run
```

**Add `--damp-run` to move the mount using live wind with LiDAR acquisition off.**

```bash
.venv/bin/lidar-sweep --wind-scan examples/downwind-range.json --path /tmp/lidar-wind-timing.csv --damp-run
```

Damp runs start when fresh wind is available and save wind and mount logs in `output/<timestamp>-measurement-damp/` with the default settings.

**Run on the mount from the saved zero with LiDAR acquisition.**

```bash
.venv/bin/lidar-sweep --wind-scan examples/downwind-range.json --path /tmp/lidar-wind-timing.csv
```

Add `--preview` to serve the live acquisition view and print a URL to open manually. The server closes when the sweep finishes saving its results.

| Setting | Effect |
| --- | --- |
| `near_m` | Start farther downwind. The default is `0`, at the outlet. |
| `wind_north_deg` | Clockwise angle from the zero beam's horizontal heading to the direction the Thies calls `0°`. Use `0` for an aligned sensor, or `270` for a due-east beam and true-north readings. |
| `baseline_elevation_deg`, `baseline_roll_deg` | Use for a tilted or rolled zero. Elevation is positive up, and roll is positive right-side down. |
| CSV `duration` | One row sets traverse seconds. With multiple rows, the first is the approach and the rest sum to the traverse time. The planner computes `az` and `el`. |

With acquisition enabled, the run waits for a valid LiDAR batch and fresh wind. With a level beam and wind straight toward the LiDAR, the example holds zero and ends 5 m in front of it. Stale wind or a target reaching or crossing the LiDAR stops the sweep.

## Fixed cross-section scan

One wind reading sets a vertical scan plane `downwind_m` from the outlet for the entire pass. Edit [`examples/cross-section-range.json`](examples/cross-section-range.json) for range, width, and heights.

The waypoint CSV carries angles and timing. Its dry run shows the commanded and simulated beam motion.

**Generate a sweep from a recorded wind sample.**

```bash
PYTHONPATH=src python3 -m lidar_feedback examples/cross-section-range.json --wind examples/wind.json > /tmp/lidar-cross-section-example.csv
```

**Export the viewer animation for the example sweep.**

```bash
.venv/bin/lidar-sweep --path /tmp/lidar-cross-section-example.csv --dry-run
```

**Generate a field sweep with `--wind-port`.** Set `--wind-north-deg` using the same heading convention as `wind_north_deg`.

```bash
PYTHONPATH=src .venv/bin/python -m lidar_feedback examples/cross-section-range.json --wind-port /dev/ttyUSB0 --wind-north-deg 0 > /tmp/lidar-cross-section.csv
```

**Export the viewer animation for the field sweep.**

```bash
.venv/bin/lidar-sweep --path /tmp/lidar-cross-section.csv --dry-run
```

**Run the field sweep on the mount with LiDAR acquisition off.**

```bash
.venv/bin/lidar-sweep --path /tmp/lidar-cross-section.csv --damp-run
```

**Run the field sweep on the mount with LiDAR acquisition.**

```bash
.venv/bin/lidar-sweep --path /tmp/lidar-cross-section.csv
```

Serial wind input uses `.deps/data_stream` and `pyserial`. For surveyed setups, use [the ENU wind scan](examples/downwind.json) or [ENU cross-section](examples/cross-section.json) and true-north wind bearings.

## Browser simulator

**Open the browser interface.**

```bash
.venv/bin/lidar-sim
```

**Add `--headless` to save a run and plots from the terminal.**

```bash
.venv/bin/lidar-sim --headless
```

**Add `--config` to choose an experiment and `--estimator` to choose the tracker.**

```bash
.venv/bin/lidar-sim --headless --config examples/simulator.json --estimator kalman
```

[Open the simulator](http://127.0.0.1:8787/) · [Simulator guide](docs/simulator.md)
