# Wind-aligned LiDAR sweeps

Run the examples from the `lidar-feedback` checkout on the LiDAR host.

## Set a new shared zero

Restore the calibrated zero pose with the beam aimed at the outlet, tracking off, and the upper axis vertical. This saves the stationary pose as the shared zero for returns, sweeps, and LiDAR position logging.

```bash
(cd ../astromount && .venv/bin/python zero_mount.py "baseline-$(date +%Y%m%d-%H%M%S).json")
```

## Return to home

Run this on the LiDAR host between scans. It moves the mount to the saved outlet zero selected by `baseline` in `../astromount/config.json`.

```bash
(cd ../astromount && .venv/bin/python point.py 0 0)
```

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

## Check the current wind

Run on the LiDAR host between scans. This prints horizontal wind speed in m/s and the direction the wind comes from in the Thies sensor frame.

```bash
.venv/bin/python -m lidar_feedback.thies --port /dev/ttyUSB0
```

Add `--watch` for continuous readings. Press **Ctrl+C** to stop.

```bash
.venv/bin/python -m lidar_feedback.thies --port /dev/ttyUSB0 --watch
```

## Live near-to-far scan

Start with the beam at the saved outlet zero. This example uses a 20 m slant range and schedules a 30 s sweep to 15 m downwind. Wet and damp runs read the anemometer throughout the sweep. A dry run reads it once.

`lidar-sweep` sends a mount stop when the scheduled motion ends, even if the beam is still catching up. The schedule includes any approach plus the traverse, or the sum of the CSV waypoint durations. Wet runs then drain and save buffered LiDAR data.

Both scan types default to a 3°/s per-joint speed limit. With an Astromount checkout that supports 6°/s, add `--speed-limit 6` to `lidar-sweep` to use that cap.

Both scan types save their results under `output/`. Wet runs save lidarmeasure’s `waterfall.png` from recorded returns. Dry runs save `scan-preview.gif`. Damp and wet runs save `scan-replay.gif` with the recorded beam and modeled plume. The lidar-sim viewer closes after export.

**Preview using one fresh wind reading.**

```bash
.venv/bin/lidar-sweep --outlet-range-m 20 --far-m 15 --traverse-s 30 --wind-port /dev/ttyUSB0 --dry-run
```

GIF export over SSH uses Firefox or Zen with Xvfb on the LiDAR host.

**Use `--damp-run` to move the mount using live wind with LiDAR acquisition off.**

```bash
.venv/bin/lidar-sweep --outlet-range-m 20 --far-m 15 --traverse-s 30 --wind-port /dev/ttyUSB0 --damp-run
```

Damp runs save `motion.png` with commanded pointing, measured pointing, and wind.

**Run with LiDAR acquisition and live wind.**

```bash
.venv/bin/lidar-sweep --outlet-range-m 20 --far-m 15 --traverse-s 30 --wind-port /dev/ttyUSB0
```

Add `--preview` to print a live acquisition URL. The server closes after the run saves its results.

Press **Ctrl+C** once to stop mount motion and LiDAR capture. Wait for `COMPLETE` while the recorder saves the final batch and plots.

| Add these flags | Effect |
| --- | --- |
| `--near-m 2 --approach-s 5` | Start 2 m downwind after a 5 s approach. Both default to zero for flag-set timing. |
| `--height-m 0.5` | Aim 0.5 m above the outlet during the traverse. |
| `--speed-limit 1` | Cap each mount joint at 1°/s. |
| `--wind-north-deg 270` | Set the clockwise offset from the zero beam's horizontal heading to sensor north. The example is for a due-east beam and true-north wind readings. |
| `--baseline-elevation-deg`, `--baseline-roll-deg` | Set a tilted or rolled zero. Elevation is positive up and roll is positive right-side down. |

The traverse aims at outlet height by default and pivots with the wind. Start at the saved outlet zero. A start pointed below the outlet at its measured range is rejected. Wet sweeps start after the first valid LiDAR batch and a fresh wind reading. Calm wind holds the mount, and stale wind stops the sweep.

Both scan types follow the plume downwind while every target stays in front of the mount. If that path would reach the side or rear, they try the same distance **upwind of the outlet**. A live sweep holds position while a wind change would switch the scan side. The GIF shows the plume drifting with the measured wind.

Use `--wind-scan` to load geometry and the anemometer port from a JSON such as [`examples/downwind-range.json`](examples/downwind-range.json). With `--wind-scan`, `--path` supplies CSV timing and the anemometer supplies the target angles. A single row sets traverse seconds. With multiple rows, the first sets the approach and the rest sum to the traverse.

## Fixed cross-section scan

Pass the measured slant range to the outlet with `--outlet-range-m`. Run a whole line each time to read the anemometer once and save a new bowtie and its wind sample before starting the sweep. Wet and damp runs reject an absolute waypoint CSV with a target behind the outlet zero.

The lowest row is at or above outlet height. Negative offsets raise the whole pattern to the outlet floor while preserving its height span. Wet and damp fixed scans require the generated CSV and its matching `.scan.json` to interpolate the path in 3D. Regenerate an older plan that aimed below the outlet.

The default bowtie schedules 5 s to approach the first corner, then 5 s per leg. Add `--approach-s 10` to `lidar-feedback` to give the first corner more time. The mount moves on to the next leg when the approach time expires.

**Damp run.** `--downwind-m 5` sets the center from the outlet, `--width-m 2.4` sets the full width, and `--speed-limit 3` caps each joint at 3°/s. `--damp-run` moves the mount with LiDAR acquisition off and saves `scan-replay.gif` with the measured beam and simulated plume.

```bash
.venv/bin/lidar-feedback examples/cross-section-range.json --wind-port /dev/ttyUSB0 --outlet-range-m 2.7 --downwind-m 5 --width-m 2.4 --output output/bowtie-5m-downwind-2.4m-wide-fresh.csv && .venv/bin/lidar-sweep --path output/bowtie-5m-downwind-2.4m-wide-fresh.csv --speed-limit 3 --damp-run
```

**Swap `--damp-run` for `--dry-run` to save `scan-preview.gif`.** Lidar-sim models the beam and plume using the same wind sample that placed the bowtie.

```bash
.venv/bin/lidar-feedback examples/cross-section-range.json --wind-port /dev/ttyUSB0 --outlet-range-m 2.7 --downwind-m 5 --width-m 2.4 --output output/bowtie-5m-downwind-2.4m-wide-fresh.csv && .venv/bin/lidar-sweep --path output/bowtie-5m-downwind-2.4m-wide-fresh.csv --speed-limit 3 --dry-run
```

**Omit the mode flag for a wet run.** This moves the mount, records LiDAR data, and saves `waterfall.png` and `scan-replay.gif`.

```bash
.venv/bin/lidar-feedback examples/cross-section-range.json --wind-port /dev/ttyUSB0 --outlet-range-m 2.7 --downwind-m 5 --width-m 2.4 --output output/bowtie-5m-downwind-2.4m-wide-fresh.csv && .venv/bin/lidar-sweep --path output/bowtie-5m-downwind-2.4m-wide-fresh.csv --speed-limit 3
```

Add `--height-m 0.5` to `lidar-feedback` to set the lower edge 0.5 m above the outlet. The default 1 m bowtie then spans 0.5–1.5 m above the outlet.

Add `--wind-north-deg` to `lidar-feedback` to set the sensor heading offset. Add `--kp 1` to `lidar-sweep` to try a higher pointing gain.

<details>
<summary>Debugging and simulator examples</summary>

**Replay a saved bowtie to debug mount motion.** Keep the CSV and its `.scan.json` together to retain the wind and geometry. Wet and damp runs save their exact plan as `motion.csv` in the run folder.

```bash
.venv/bin/lidar-sweep --path output/bowtie-5m-downwind-2.4m-wide-fresh.csv --speed-limit 3 --damp-run
```

**Generate the example bowtie from `examples/wind.json`.**

```bash
.venv/bin/lidar-feedback examples/cross-section-range.json --wind examples/wind.json --output output/bowtie-example.csv
```

**Export the viewer animation for the saved example.**

```bash
.venv/bin/lidar-sweep --path output/bowtie-example.csv --dry-run
```

**Add `--pattern raster` to sweep horizontal rows across the wind.**

```bash
.venv/bin/lidar-feedback examples/cross-section-range.json --wind examples/wind.json --pattern raster --output output/raster-example.csv
```

**Simulate a bowtie with wind blowing from the LiDAR toward the outlet.**

```bash
.venv/bin/lidar-sim --config examples/bowtie-aligned.json
```

**Simulate the same bowtie with wind blowing across the outlet aim.**

```bash
.venv/bin/lidar-sim --config examples/bowtie-orthogonal.json
```

Serial wind input uses `.deps/data_stream` and `pyserial`. For surveyed setups, use [the ENU wind scan](examples/downwind.json) or [ENU cross-section](examples/cross-section.json) and true-north wind bearings.

</details>

## Replot a field recording

Live field captures write their data to `../lidarmeasure/output/` by default.

**Replot the newest saved capture with detector data.**

```bash
(cd ../lidarmeasure && /usr/bin/python3 -I plot_waterfall.py)
```

**Pass a run folder to replot that capture’s waterfall.** Replace the example folder with your run.

```bash
(cd ../lidarmeasure && /usr/bin/python3 -I plot_waterfall.py output/20261202T004351238337Z-measurement)
```

**Add `--subtract-background` to save a background-subtracted waterfall.**

```bash
(cd ../lidarmeasure && /usr/bin/python3 -I plot_waterfall.py --subtract-background)
```

**Replot mount motion for a saved capture or a damp run.** Replace the example run folder with the one you want.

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
