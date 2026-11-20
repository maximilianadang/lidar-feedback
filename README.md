# Wind-aligned LiDAR sweeps

## Live near-to-far scan

`lidarmove.py --wind-scan` streams Thies wind measurements during a sweep.
The scan line pivots about the local vertical through the outlet. The time
schedule moves the target from `near_m` to `far_m` along the latest horizontal
downwind bearing at the outlet's elevation. Changes in wind speed leave the
scheduled progress and distances fixed.

The existing `--path` CSV supplies the timing. The first row schedules the
approach to the near point, and the remaining durations schedule the traverse.
A one-row CSV schedules the traverse alone. In this mode the coordinates come
from the surveyed geometry and wind. The far target holds its last bearing
while the mount settles as usual. The normal readiness gate starts motion
after LiDAR acquisition, and the wind reader requires a fresh usable sample.
Loss of fresh wind during the sweep stops it. The sweep log records the wind
readings used in pointing decisions.

Validate the example configuration and the existing CSV on the LiDAR host:

```bash
python3 ../lidarmeasure/lidarmove.py --wind-scan examples/downwind.json --dry-run
```

For a test, use surveyed outlet, LiDAR and baseline coordinates, the calibrated
wind north bearing, and your normal timing CSV. Supply the same saved baseline
that was used for the survey. The native astromount Python environment needs
`pyserial` and access to the anemometer port.

```bash
cd ../lidarmeasure
./run-python lidarmove.py --wind-scan /absolute/path/to/surveyed-downwind.json \
  --path /absolute/path/to/motion.csv --baseline /absolute/path/to/baseline.json
```

## Fixed cross-section scan

Use one anemometer reading to lay out a vertical scan plane perpendicular to the
wind, at a fixed distance downwind of the dust outlet. The planner generates a
timed azimuth/elevation sweep for the existing `lidarmeasure` acquisition and
mount controller. It holds that plane for one pass. Take a new wind reading and
generate a new sweep for the next pass.

### Generate and validate a sweep

From `lidar-feedback`, with Python 3.10 or later:

```bash
PYTHONPATH=src python3 -m lidar_feedback examples/cross-section.json \
  --wind examples/wind.json > /tmp/cross-section.csv
python3 ../lidarmeasure/lidarmove.py --path /tmp/cross-section.csv --dry-run
```

The example uses a west wind and scans a 6 m wide plane 10 m east of the outlet,
at three heights. The planned sweep is 90 seconds including the initial
approach. Use one height for a single crosswind traverse. These dimensions and
timings illustrate the format. Use a surveyed configuration for a field run.

After dry-run validation with the surveyed configuration, the existing live
acquisition command takes the same CSV. It waits for a valid LiDAR batch before
starting the sweep. Use the same saved mount baseline that you surveyed.

```bash
cd ../lidarmeasure
./run-python lidarmove.py --path /tmp/cross-section.csv --baseline /absolute/path/to/baseline.json
```

The input `duration` values schedule continuous motion in the existing
controller. The first duration is time to approach the first point from the
current pointing. The other durations are per segment. LiDAR is recorded during
those segments, including the transitions between rows. The controller
interpolates in azimuth and elevation between waypoints.

## Configure the site

| Setting | Meaning |
| --- | --- |
| `source_enu_m`, `lidar_enu_m` | Outlet and LiDAR origin in east, north, up meters from the same surveyed reference. |
| `baseline_azimuth_deg`, `baseline_elevation_deg` | Surveyed direction of the LiDAR beam at the saved mount baseline. Azimuth is clockwise from true north and elevation is positive up. |
| `baseline_roll_deg` | Roll at that baseline, positive right-side down. Defaults to `0` for a level roll axis. |
| `downwind_m` | Distance from the outlet to the plane, measured along the wind. |
| `width_m`, `samples_per_row` | Full crosswind width and number of evenly spaced waypoints per row, including both edges. |
| `height_offsets_m` | Row heights relative to the outlet. Rows alternate direction and run in this order. |
| `approach_duration_s`, `segment_duration_s` | Time assigned to the first approach and each subsequent segment. |

The Python API `plan_scan(ScanConfig(...), WindReading(...))` also returns the
survey-frame position and expected range of each waypoint.

## Wind input

To read the Thies 3D anemometer directly, put the `data_stream` checkout at
`.deps/data_stream` and use a Python environment with `pyserial` installed.
Run from this checkout and substitute the anemometer's serial device path.

```bash
PYTHONPATH=src .venv/bin/python -m lidar_feedback examples/cross-section.json \
  --wind-port /dev/serial/by-id/YOUR_ANEMOMETER_ADAPTER > /tmp/cross-section.csv
```

This listens for one streaming telegram using `data_stream`'s serial reader
and closes the port before writing the sweep. The default baud rate is 9600.
Use `--wind-baud` if the instrument is configured differently. Set
`--wind-north-deg` to the surveyed true bearing of the instrument's north mark
if it is rotated clockwise away from true north. Use zero if north alignment
has already been applied. [Thies 3D operating instructions](https://www.thiesclima.com/db/dnl/4.383x.xx.xxx_US-Anemometer-3D_e.pdf)

For replay, supply one JSON object from `--wind` or one line from stdin. The
object contains `speed_m_s` and `wind_from_deg`. Direction is the true bearing
the wind comes from. If the instrument reports the direction the wind moves
toward, convert it with `(toward_deg + 180) % 360`. Wind speed must be positive.
The configured downwind distance determines where the plane sits.

```bash
printf '%s\n' '{"speed_m_s": 3.2, "wind_from_deg": 270}' \
  | PYTHONPATH=src python3 -m lidar_feedback examples/cross-section.json
```

## Checks

```bash
PYTHONPATH=src python3 -m unittest discover -s tests -v
```
