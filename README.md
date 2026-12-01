# Wind-aligned LiDAR sweeps

## Browser simulator

Run a simulated dust release and watch the achieved beam cross the plume. The
browser shows the gimbal on its box, the outlet, a wind-aligned section through
the parcels and the instantaneous LiDAR range profile. The settings accept a
horizontal separation and bearing, a common outlet and beam height, independent
east/north/up vectors for the outlet and wind, and a finite release duration.
Both velocity vectors point **toward** the direction of travel. The default
**Follow plume** mode starts with the achieved beam aimed at the outlet. As
dust leaves, the mount follows the estimated center of the released cloud,
including its continued drift after the outlet closes. The cross-section
moves with that estimate.

Use **Plume estimator** to switch between the original fixed-gain observer and the
Kalman filter during a run or while paused. Both start from the current estimated
center at handoff. Entering Kalman mode initializes its uncertainty from
**Initial centroid σ**, the standard deviation per axis. The next lidar profile goes to the selected
estimator. The live cross-section shows its east, north and up standard deviations.

**Tracking policy** switches independently of the estimator, including while paused.
**Centroid only** is the default. **Centroid + breadth** sweeps crosswind about the
moving centroid prediction. In **Scan geometry**, set the flank-to-flank span
(default 2 m) and full cycle (8 s), then **Apply & restart** to use the new settings.
The reference crosses the center twice per cycle. Each switch into the sweep starts
at zero offset and preserves the estimator, particles, and current mount pose.
The achieved beam still follows the AM5N joint dynamics. The dashed span on the
live cross-section shows the requested sweep and gold cells show recent coverage.

From this repository, install the optional simulator dependencies and start the
local server. The scan-planning CLI continues to use the Python standard library.

```bash
python3 -m venv .venv
.venv/bin/python -m pip install -e '.[sim]'
.venv/bin/lidar-sim
```

Open the [local simulator](http://127.0.0.1:8787/). The landing screen pairs the live
field, cross-section and range profile with six settings groups. On smaller screens,
use the settings group selector to change controls while watching the experiment.
On phones the live view selector also lets you choose which plot to watch.

Under **LiDAR setup**, choose
**1 MHz** for a 149.90 m ambiguity interval or **10 MHz** for 14.99 m.
Set **Pulse width** to the optical intensity FWHM in nanoseconds (default 3.5).
**Range measurement** selects the signal used by both the centroid tracker and the
crosswind width measurement. **Equivalent concentration** is the default. With
**Photon counts**, the detector integrates each 100 ms exposure along the achieved
beam. The tracker weights each bin by its positive excess above the expected
background and applies the **Photon detector** threshold (default 5 net counts per bin).
The live range profile and saved waterfall show the raw counts from that same exposure.
The mount applies its next command at the end of the exposure.
Select **Apply & restart** to run the same seeded release with the chosen timing.
Typical field tests last 4–12 s. The default **Follow plume** run opens
the outlet for 8 s and observes the plume for another 4 s, for a 12 s run.
**Release duration** and **Observation tail** can be adjusted independently.
The pattern menu also includes **Crosswind raster**,
**Near-to-far downwind**, and **Mount path CSV**. **Apply & restart** starts a
seeded experiment with the displayed settings. Pause, orbit or change the time
scale to inspect a pass. **Finish & plot** advances the same simulation to the
end. Scroll below the experiment or choose **View figures** to see the completed
plots and download the run. The browser assets, including Three.js r180, are served from the checkout.

The headless command runs the same model and saves the same figures. JSON files
can override any subset of the experiment settings. A saved run's complete
`config.json` can be supplied to either entry point for replay. Use
`pulse_rate_hz` = 10000000 or 1000000 and a positive `pulse_width_ns` in JSON.
Saved runs without a pulse width replay with the original 3.5 ns width.
For older archived runs with no rate recorded, the loader assumes the earlier
1 MHz acquisition profile.

```bash
.venv/bin/lidar-sim --headless --config examples/simulator.json
.venv/bin/lidar-sim --headless --config examples/simulator.json --estimator kalman
.venv/bin/lidar-sim --headless --config examples/simulator.json --scan-policy centroid_breadth
.venv/bin/lidar-sim --config examples/centroid-breadth.json
.venv/bin/lidar-sim --headless --config examples/centroid-breadth.json --measurement-source photons
.venv/bin/lidar-sim --headless --config examples/simulator.json --pulse-rate-mhz 1 --pulse-width-ns 3.5
.venv/bin/lidar-sim --headless --path ../lidarmeasure/motion.csv
```

Each completed run gets its own directory under `simulation-runs/`. Use
`--output DIR` to select another parent directory. The browser also offers a
ZIP download. Outputs include scientific figures, per-tick telemetry,
configuration and a summary. The numerical fields in `fields.npz` include
time and range axes, the full range–time concentration matrix, the section's
ENU origin at each tick, the airborne dust centroid, mean slab concentration,
mean beam samples and the number of observations in each cell. In follow mode,
crosswind and vertical coordinates are relative to the moving section center.
With `measurement_source: "photons"`, `fields.npz` also contains `raw_counts`,
`expected_dust_counts`, `background_counts_per_bin` and `photon_exposure_edges_s`.
Each count row spans two adjacent time edges. The concentration matrix and section
map describe the modeled concentration along the actual trajectory in either mode.
The JSON settings `photon_reference_counts`, `photon_background_cps`,
`photon_mass_extinction_m2_kg`, `photon_threshold_counts` and `photon_seed`
make the detector run reproducible independently of the particle seed.
The archive records the starting estimator and each live switch as
`[tick, estimator]` in `config.json`. Each switch takes effect after that tick's
sample. Replaying the config reproduces the handoffs. An explicit
`--estimator fixed_gain` or `--estimator kalman` runs that estimator throughout.
The policy uses the same replay format in `scan_policy_switches`.
`--scan-policy centroid` or `--scan-policy centroid_breadth` overrides only the policy history.
`telemetry.csv` records the estimator that processed each sample and the centroid
standard deviation along the achieved beam in meters. `centroid_covariance_enu_m2`
in `fields.npz` holds the full 3 × 3 covariance per sample, with NaNs for samples
without a covariance estimate.
Unvisited cells in the sampled map are NaN and display in gray.

| Figure | What it measures |
| --- | --- |
| `tracking.png` (Follow plume) | Estimated and actual downwind centroid position, beam-to-centroid distance, and crosswind width from achieved profiles alongside the particle reference. |
| `section.png` | Time-average mass concentration in a thin slab versus the time-sampled concentration along the achieved scan. |
| `waterfall.png` | Dust return versus apparent range and time. The overlay shows the beam–section intersection folded at the same pulse period. |
| `motion.png` | Commanded and achieved azimuth/elevation and the two physical joint rates. The dotted line ends the scheduled trajectory. |

### Model and validation

**Crosswind breadth.** Both follow policies measure the full width at half maximum
(FWHM) of the strongest sampled peak. With photon feedback this is the width of
the background-subtracted return, which includes range loss and extinction. Each achieved range gate is
placed in the moving cross-section using the pulse order nearest the estimated
center's projection onto the ray. Gates within the section slab and one kernel σ
of center height contribute to a crosswind bin, independently of acceptance by
the centroid tracker. If the slice could contain a full ambiguity interval along
the beam, the profile supplies no width samples. Returns from other pulse orders
can still contaminate the chosen interval.

The transect keeps the latest mean signal per bin for half a sweep cycle.
A width requires contiguous samples bracketing both half-maximum crossings,
observations on both sides of the estimated center, and a half-maximum above
or equal to the tracking threshold. Unobserved bins stay unknown. Coverage is
the fraction of the displayed crosswind bins visited during that window. Drift
and growth within the window can bias a resolved width.

For evaluation, a separate Gaussian-smoothed particle-density transect through
the true centroid supplies a reference FWHM. `telemetry.csv` contains both widths,
the policy, the scheduled offset, and recent coverage. In `summary.json`,
`tracking.by_scan_policy` reports centroid and width RMS errors, coverage, and
the number of resolved and scored width samples. Read width error together with
those counts. The example `centroid-breadth.json` places the outlet east of the
lidar and uses a 3 m sweep so both estimators can sample the flanks at the modeled slew limit.

**Plume following.** At release time the simulator solves the actual gimbal
pose for the surveyed outlet. It estimates the cloud center by averaging the
predicted displacement of parcels emitted so far. The estimate accounts for
outlet velocity, entrainment, wind, settling and the scheduled cutoff. A gate
around the predicted slant range selects above-threshold returns on the achieved
beam. The tracker uses the pulse order nearest the transport prediction and
averages signed range differences across the wrap. It falls back to prediction
when the gate is empty or its half-width reaches half the ambiguity interval.
An accepted delay alone cannot distinguish targets separated by a whole interval.
The mount aims up to two
seconds ahead to compensate for its pointing-loop lag.

**Wind prediction** in the field view means the current sample has no accepted
range update. The fixed-gain observer gradually relaxes its correction toward the
transport prediction. The Kalman filter carries the previous offset forward and
adds process uncertainty. When the estimate leaves the mount's front-facing
workspace, the controller commands zero joint rates and checks for re-entry
each tick. **Beam to centroid** measures tracking quality using the independent
particle positions. This distance can grow when the plume outruns the mount,
deposition shifts the airborne center, or the plume leaves detection range.

**Kalman model.** The state is the 3D displacement of the airborne mass centroid
from the nominal wind-and-outlet trajectory. Wind and release timing supply its
nominal velocity. Each tick adds `process_sigma_m_sqrt_s² × dt` to the three
diagonal elements of the position covariance. A range return measures one
projection of the centroid along the achieved unit ray `u`. The filter computes
its gain as `P u / (uᵀ P u + range_sigma_m²)` from the predicted covariance.
It rejects innovations beyond three standard deviations and coasts when that
interval makes the pulse order ambiguous. Changing the ray direction can give
information about additional components.

The covariance describes uncertainty in the estimated center, conditional on
the modeled transport, known mount pose and selected pulse order. The displayed
dust distribution describes the physical spread of particles. The initial
per-axis σ (0.50 m), process noise (0.20 m/√s), and centroid-range error σ
(0.35 m) are exploratory settings. The last parameter includes how well a slice
through the plume represents its center. Field calibration would require range
residuals against an independently known center. Simulated parcel positions are
used only for evaluation of the tracker. [Kalman prediction and update equations](https://stonesoup.readthedocs.io/en/stable/auto_tutorials/01_KalmanFilterTutorial.html)

**Mount.** The numerical model follows the AM5N software used by
`lidarmeasure/mount_motion.py`. It interpolates CSV targets in baseline azimuth
and elevation, or evaluates the plume and downwind targets in survey coordinates. It then
solves for the two joint offsets. In the front/right/down baseline frame, the
rotation is `Ry(lower) Rz(−upper)`. The lower pitch carries the upper yaw axis.
Both the browser assembly and the detector use this composition. By default
the level baseline faces the outlet in follow mode and the fixed section in
other modes. With coincident instruments the horizontal wind bearing supplies
the default heading. **Mount & site** accepts a surveyed baseline azimuth,
elevation and roll. The other patterns also allow starting at the saved
baseline. Targets must lie on the
front-facing branch of the pinned reference implementation.
[Kinematics](https://github.com/maximilianadang/astromount/blob/586e2d035f6e311ec2522aab257cfccc6b92035e/astromount_kinematics.py)

The joint feedback loop runs at 10 Hz with gain 0.5/s, a 0.01° joint
deadband, a 3°/s sweep rate ceiling and firmware rate quantization. To compare
the same release with uncapped joint commands, choose **Mount & site → Joint
slew rate limit → Off** and **Apply & restart**, or pass `--no-slew-limit` on the CLI.
The proportional gain, command cadence and motor lag still apply. Following
continues through the observation tail. The scheduled raster, traverse and CSV
paths hold the last target for three stationary samples or report the 30 s
arrival timeout. The independent joint-rate model interpolates bench measurements at
0.025, 0.05 and 0.10°/s. Higher speeds use the nominal encoded rate.
Replaying 153 intervals from a separate two-axis command recording gave
joint-position RMS errors of 0.0083° lower and 0.0088° upper against firmware
readouts. The additional first-order motor lag defaults to zero. Torque,
backlash and optical alignment require separate hardware characterization.
[Controller](https://github.com/maximilianadang/astromount/blob/586e2d035f6e311ec2522aab257cfccc6b92035e/astromount_control.py)
· [Bench measurements](https://github.com/maximilianadang/astromount/blob/586e2d035f6e311ec2522aab257cfccc6b92035e/CONTROL_FINDINGS.md)

**Plume.** The default active powder feed is 5 g/s, based on the September 17
feeder telemetry (2.0836 mm/s of forward travel × 2.4 g/mm). The default
8 s release therefore emits 40 g in the model. Particles leave at the gas exit velocity. The
66 mm outlet and the default gas speed of 15.89 m/s come from the adjacent
`adrian_experiment/End_to_End_Model_Earth_V7_Aug15_1bar.py`. The example
points the outlet east and slightly up. Wind, outlet direction and speed,
mass flow, and release duration can be varied independently. The
browser accepts g/s and JSON uses `mass_rate_mg_s`. Changing the parcel count
changes numerical sampling while preserving the specified released mass.

Equal-mass parcels leave a disk normal to the configured outlet
velocity at evenly spaced times during the release. Each starts at the outlet
velocity and relaxes exponentially toward the 3D wind plus a downward settling
speed. The solver integrates this drift exactly, including partial birth steps.
Independent Gaussian displacements have variance `2 K Δt` along each axis for
constant isotropic eddy diffusivity `K`. Parcels reaching the ground at a step
boundary deposit their mass. These are adjustable bulk dispersion assumptions
for uniform wind. The simulator follows the dust through the release and
observation tail, including periods after the mount has settled. At zero
horizontal wind the configured calm bearing orients the scan plane.
[Random-displacement formulation](https://docs.oceanparcels.org/en/stable/user_guide/examples/tutorial_diffusion.html)

**Measurement.** The live section bins only the parcels inside the selected
slab and divides their mass by cell volume. Independently, the achieved beam
weights parcels by a normalized Gaussian transverse kernel. A parcel at true
range `r` contributes at `r modulo (c / (2 f))` for pulse rate `f`, with
zero range at the LiDAR. Returns from different pulse orders add. The pulse
response wraps across the period boundary before the recorded gates are selected.
The 800 ps gates and
default 3.5 ns pulse from the adjacent acquisition profile give 0.1199 m gate
spacing and 0.5246 m pulse FWHM in range. Changing the pulse width updates
the Gaussian echo response and the centroid tracker's range gate. Kernel
smoothing also contributes to the range response. At 10 MHz, the full period
occupies 125 gates (14.99 m). At 1 MHz a full period spans 1250 gates (149.90 m)
and the default 1200-gate window records the first 143.90 m. In telemetry,
`section_range_m` is geometric, and `section_apparent_range_m` and
`return_range_m` use the pulse-referenced axis. A section sample can include
dust from other pulse orders along the same beam.

The confirmed field optics are a 520 nm transmitter and a 10 nm FWHM receiver
filter. The default return is reported as equivalent concentration per pulse (mg/m³)
under uniform single-scatter optics. Absolute photon counts would require measured
backscatter, throughput, overlap and background. The cross-section marker is the
forward ray–plane intersection. Parallel or backward intersections are omitted.
[Acquisition settings](https://github.com/maximilianadang/lidarmeasure/blob/569672ccdb0f6441c5070262976627e66c357e44/lidar-settings.json)

**Photon-count waterfalls.** Replay both example geometries with both estimators
and scan policies using the simulator environment.

```bash
.venv/bin/python examples/photon_waterfalls.py --reference-counts 1 --background-cps 6250
.venv/bin/python examples/photon_waterfalls.py --pulse-rate-mhz 1 10 --pulse-width-ns 3.5
.venv/bin/python examples/photon_waterfalls.py --measurement-source photons --estimators kalman --scan-policies centroid centroid_breadth
```

For each rate the example saves two figures and an NPZ with expected dust
counts, mean background and sampled integer counts. A two-rate comparison
writes to `1MHz/` and `10MHz/` with the same seeds and a shared count scale.
Each pixel accumulates photons in one 800 ps bin over a 100 ms exposure.
The reference gain is the expected
optically thin dust count at a true range of 15 m, for 1 mg/m³ and one million
pulses. The example background gives 5 counts per pixel at 10 MHz. Both
parameters are illustrative and can be replaced with measurements.

The replay assumes uniform dust optics and full transmitter–receiver overlap at
the plume. It uses inverse-square collection and two-way transmission at true
range, then sums all pulse orders and applies the configured optical pulse response. The
default mass extinction of 3,799 m²/kg follows the 380 nm silica spheres in
Adrian's Earth V7 model. Each exposure averages the two endpoint rates. A Poisson
draw adds shot noise to the dust signal and uniform sky and dark background.
This low-flux model omits detector dead time and static echoes. With concentration
feedback the example replays the detector along the achieved trajectory. With photon
feedback it saves the detector draws that drove that trajectory. Both modes associate
exposures with the beam direction at the closing tick. The panel seeds in the NPZ
reproduce individual draws when comparing a subset or changing the panel order.

To add an estimator, implement the `CentroidTracker` interface in `tracking.py`
and register its class in `TRACKERS`. At a live switch the incoming tracker receives
the time and estimated ENU position and initializes its own internal state. Scan
policies declare their crosswind offset in `policies.py`. The browser selectors
and waterfall grid use the registered names and labels.

The simulator tests include the surveyed initial boresight, tracking after
shutoff, range-update gating, loss of mount reach, pulse/range normalization,
analytic parcel trajectories, diffusion variance, mass conservation, mount
saturation, lag and settling. The additional hardware replay test runs when the referenced
astromount checkout is available at `.deps/astromount`.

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
