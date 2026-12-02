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

## Stationary measurements

**Record for the configured duration.** Edit `profiles.measurement.duration_ms` in `../lidarmeasure/lidar-settings.json`. For 30 seconds, set it to `30000`.

```bash
(cd ../lidarmeasure && ./run-python lidarmeasure.py)
```

**Add `--duration-ms` to override the duration for one run.** This records for 30 seconds.

```bash
(cd ../lidarmeasure && ./run-python lidarmeasure.py --duration-ms 30000)
```

**Add `--preview` to watch returns during the timed recording.**

```bash
(cd ../lidarmeasure && ./run-python lidarmeasure.py --preview)
```

**Add `--until-stopped` to keep recording while you aim.**

```bash
(cd ../lidarmeasure && ./run-python lidarmeasure.py --until-stopped --preview)
```

Press **Ctrl+C** once in the acquisition terminal to stop and save. Run folders and plots are under `../lidarmeasure/output/`.

Open the printed preview URL. If you started the recording over SSH, first run the printed port-forward command in a second terminal on your computer.

## Install the field and simulator commands

```bash
python3 -m venv .venv
```

```bash
.venv/bin/python -m pip install -e '.[field]'
```

## Live near-to-far scan

Start with the beam at the saved outlet zero. This example uses a 20 m slant range to the outlet and scans from the outlet to 15 m downwind in 30 s. Pass the range, timing, and anemometer port directly.

**Preview using one fresh wind reading.**

```bash
.venv/bin/lidar-sweep --outlet-range-m 20 --far-m 15 --traverse-s 30 --wind-port /dev/ttyUSB0 --dry-run
```

A dry run saves `scan-preview.gif`, replay settings, and plots under `output/`. SSH export uses Firefox or Zen with Xvfb on the LiDAR host.

**Use `--damp-run` to move the mount using live wind with LiDAR acquisition off.**

```bash
.venv/bin/lidar-sweep --outlet-range-m 20 --far-m 15 --traverse-s 30 --wind-port /dev/ttyUSB0 --damp-run
```

**Run with LiDAR acquisition and live wind.**

```bash
.venv/bin/lidar-sweep --outlet-range-m 20 --far-m 15 --traverse-s 30 --wind-port /dev/ttyUSB0
```

Add `--preview` to print a live acquisition URL. The server closes after the run saves its results.

Press **Ctrl+C** once to stop mount motion and LiDAR capture. Wait for `COMPLETE` while the recorder saves the final batch and plots.

| Add these flags | Effect |
| --- | --- |
| `--near-m 2 --approach-s 5` | Start 2 m downwind after a 5 s approach. Both default to zero for flag-set timing. |
| `--speed-limit 1` | Cap each mount joint at 1°/s. |
| `--wind-north-deg 270` | Set the clockwise offset from the zero beam's horizontal heading to sensor north. The example is for a due-east beam and true-north wind readings. |
| `--baseline-elevation-deg`, `--baseline-roll-deg` | Set a tilted or rolled zero. Elevation is positive up and roll is positive right-side down. |

The target stays at outlet height and pivots with the wind. A live acquisition waits for a valid LiDAR batch and fresh wind. Stale wind or a target reaching or crossing the LiDAR stops the sweep.

Use `--wind-scan` to load a saved geometry JSON such as [`examples/downwind-range.json`](examples/downwind-range.json). Use `--path` for saved CSV timing. A single row sets traverse seconds. With multiple rows, the first sets the approach and the rest sum to the traverse. The wind supplies the target angles.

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

## Replot a field recording

Live field captures write their data to `../lidarmeasure/output/` by default. Use the saved run folder for a specific capture.

**Replot the newest saved capture with detector data.**

```bash
(cd ../lidarmeasure && /usr/bin/python3 -I plot_waterfall.py)
```

**Add `--subtract-background` to save a background-subtracted waterfall.**

```bash
(cd ../lidarmeasure && /usr/bin/python3 -I plot_waterfall.py --subtract-background)
```

**Replot mount motion for a saved capture.** Replace the example run folder with the one you want.

```bash
(cd ../lidarmeasure && /usr/bin/python3 -I plot_motion.py output/20261202T003336398710Z-measurement)
```

For range limits, color caps, and manual background bands, see the [lidarmeasure plotting commands](https://github.com/maximilianadang/lidarmeasure#replot-a-recording).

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
