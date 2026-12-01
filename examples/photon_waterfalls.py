"""Compare low-flux photon-count replays of the two example plume geometries."""

import argparse
import json
import math
from dataclasses import asdict, replace
from pathlib import Path

import numpy as np
from matplotlib.backends.backend_agg import FigureCanvasAgg
from matplotlib.cm import ScalarMappable
from matplotlib.colors import PowerNorm
from matplotlib.figure import Figure

from lidar_feedback.simulator.__main__ import add_laser_arguments, laser_overrides
from lidar_feedback.simulator.config import GATE_M, GATE_PS, MEASUREMENT_SOURCES, PERIOD, Experiment
from lidar_feedback.simulator.model import Simulation
from lidar_feedback.simulator.photon_counts import (
    AIR_EXTINCTION_M1, REFERENCE_PULSES, REFERENCE_RANGE_M, PhotonBudget, replay_photon_counts,
)
from lidar_feedback.simulator.policies import POLICIES
from lidar_feedback.simulator.tracking import TRACKERS


HERE = Path(__file__).resolve().parent
GEOMETRIES = {"north": "simulator.json", "east": "centroid-breadth.json"}


def plot_waterfalls(folder, geometry, cfg, counts, time_edges, range_edges, budget, vmax, *,
                    estimators=TRACKERS.keys(), policies=POLICIES.keys()):
    rows, columns = len(estimators), len(policies)
    if not rows or not columns or counts.shape[:2] != (rows, columns):
        raise ValueError("The photon waterfall axes must match the selected estimators and policies.")
    width, height = max(10, 2.4 + 4.2 * columns), 2.65 + 2.4 * rows
    fig = Figure(figsize=(width, height), facecolor="white")
    FigureCanvasAgg(fig)
    axes = fig.subplots(rows, columns, sharex=True, sharey=True, squeeze=False)
    scale = ScalarMappable(norm=PowerNorm(gamma=0.5, vmin=0, vmax=vmax), cmap="magma")
    fig.subplots_adjust(left=0.95/width, right=1-1.8/width, bottom=1.13/height, top=1-1.4/height,
                        hspace=0.34, wspace=0.12)
    fig.text(0.05, 1-0.4/height, f"Simulated photon counts  ·  outlet {geometry} of lidar", size=20, weight="bold")
    fig.text(0.05, 1-0.77/height, f"{cfg.separation_m:g} m standoff   ·   {cfg.pulse_rate_hz/1e6:g} MHz"
             f"   ·   {cfg.pulse_width_ns:g} ns FWHM"
             f"   ·   Feedback from {MEASUREMENT_SOURCES[cfg.measurement_source].lower()}"
             f"   ·   dashed line marks outlet closure at {cfg.release_s:g} s", size=11)
    for i, e in enumerate(estimators):
        for j, p in enumerate(policies):
            ax = axes[i, j]
            if counts.shape[2]:
                ax.imshow(counts[i, j].T, aspect="auto", origin="lower", interpolation="nearest",
                          extent=(time_edges[0], time_edges[-1], range_edges[0], range_edges[-1]),
                          cmap=scale.cmap, norm=scale.norm)
            else:
                ax.text(0.5, 0.5, "No completed exposure", transform=ax.transAxes, ha="center")
            ax.axvline(cfg.release_s, ls=(0, (4, 3)), lw=1, color="white", alpha=0.8)
            estimator = TRACKERS[e].label if e in TRACKERS else e
            policy = POLICIES[p].label if p in POLICIES else p
            ax.set_title(f"{estimator}  /  {policy}", loc="left", size=11, weight="bold")
            y_ticks = np.linspace(0, range_edges[-1], 4)
            ax.set_yticks(y_ticks, labels=[f"{value:.0f}" for value in y_ticks])
            ax.set_xticks(np.arange(0, time_edges[-1] + 1, 2))
            ax.tick_params(length=3, labelsize=9)
            if i == rows - 1:
                ax.set_xlabel("Time since release (s)")
            if j == 0:
                ax.set_ylabel("Apparent range (m)")
    cb = fig.colorbar(scale, cax=fig.add_axes([1-1.45/width, 0.30, 0.18/width, 0.38]))
    cb.set_label(f"Detected counts per {GATE_PS} ps bin per {1000 * PERIOD:g} ms", labelpad=9)
    ticks = [0, 5] + [k * 10**d for d in range(1, math.ceil(math.log10(max(vmax, 10))) + 1)
                      for k in (1, 3)]
    cb.set_ticks([v for v in ticks if v < 0.88 * vmax] + [vmax])
    cb.ax.tick_params(labelsize=9)
    background = budget.background(cfg.pulse_rate_hz * PERIOD)
    fig.text(0.05, 0.44/height, f"Assumed gain of {budget.reference_counts:g} net count per mg/m³ at"
             f" 15 m per million pulses. Background averages {background:g} counts per bin per exposure.",
             size=10, color="#33475a")
    fig.text(0.05, 0.20/height, "One Poisson realization per panel. All panels share a square-root color scale.",
             size=9, color="#465766")
    fig.savefig(folder / f"{geometry}-photon-counts.png", dpi=170)


def run_waterfalls(folder, configs, budget, photon_seed, *, estimators=TRACKERS.keys(), policies=POLICIES.keys()):
    if len(configs) != len(GEOMETRIES) or not estimators or not policies:
        raise ValueError("Supply one config per example geometry and at least one estimator and policy.")
    configs = [replace(cfg, photon_reference_counts=budget.reference_counts, photon_seed=photon_seed,
                       photon_background_cps=budget.background_cps,
                       photon_mass_extinction_m2_kg=budget.mass_extinction_m2_kg) for cfg in configs]
    folder.mkdir(parents=True, exist_ok=True)
    signal, raw, seeds = [], [], []
    time_edges = range_edges = None
    estimator_indices = {name: i for i, name in enumerate(TRACKERS)}
    policy_indices = {name: i for i, name in enumerate(POLICIES)}
    for g, cfg in enumerate(configs):
        for estimator in estimators:
            for policy in policies:
                # A subset or reordering of panels reuses the original random streams.
                seed = (photon_seed, g, estimator_indices[estimator], policy_indices[policy])
                sim = Simulation(replace(cfg, estimator=estimator, scan_policy=policy, photon_seed=seed))
                if sim.sensor.receiver is None:
                    expected_dust, counts = replay_photon_counts(sim, budget, np.random.default_rng(seed))
                else:
                    while not sim.done:
                        sim.advance()
                    expected_dust, counts = sim.sensor.receiver.arrays()
                times = np.array([s.time_s for s in sim.samples])
                ranges = np.arange(len(sim.obs.ranges) + 1) * GATE_M
                if time_edges is None:
                    time_edges, range_edges = times, ranges
                elif not np.array_equal(times, time_edges) or not np.array_equal(range_edges, ranges):
                    raise ValueError("Panels in a comparison must have the same exposure times and range gates.")
                seeds.append(seed)
                signal.append(expected_dust)
                raw.append(counts)
    shape = (len(configs), len(estimators), len(policies), len(time_edges)-1, len(range_edges)-1)
    signal = np.stack(signal).reshape(shape)
    raw = np.stack(raw).reshape(shape)
    metadata = {
        "budget": asdict(budget), "reference_pulses": REFERENCE_PULSES, "reference_range_m": REFERENCE_RANGE_M,
        "reference_concentration_mg_m3": 1, "air_extinction_m1": AIR_EXTINCTION_M1, "wavelength_nm": 520,
        "filter_fwhm_nm": 10, "bin_ps": GATE_PS, "exposure_s": PERIOD,
        "photon_seed": photon_seed, "geometry_configs": [asdict(cfg) for cfg in configs],
        "axis_order": ["geometry", "estimator", "scan_policy", "time_bin", "apparent_range_bin"],
        "geometry": list(GEOMETRIES), "estimator": list(estimators), "scan_policy": list(policies),
    }
    if all(cfg.pulse_width_ns == configs[0].pulse_width_ns for cfg in configs):
        metadata["pulse_fwhm_ns"] = configs[0].pulse_width_ns
    background = np.array([budget.background(cfg.pulse_rate_hz * PERIOD) for cfg in configs])
    np.savez_compressed(folder / "photon-waterfalls.npz", metadata=json.dumps(metadata),
                        panel_photon_seeds=np.asarray(seeds).reshape(*shape[:3], 4),
                        time_edges_s=time_edges, apparent_range_edges_m=range_edges,
                        expected_dust_counts=signal, background_counts_per_bin=background, raw_counts=raw)

    for g, (geometry, cfg) in enumerate(zip(GEOMETRIES, configs)):
        total = signal[g] + background[g]
        per_pulse = total.sum(axis=-1).max(initial=0) / (cfg.pulse_rate_hz * PERIOD)
        print(f"{geometry} at {cfg.pulse_rate_hz / 1e6:g} MHz: peak expected {total.max(initial=0):.1f}/bin, "
              f"peak raw {raw[g].max(initial=0)}/bin, peak {per_pulse:.4g} expected counts/pulse")
    return raw, time_edges, range_edges


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    add_laser_arguments(parser, multiple_rates=True)
    parser.add_argument("--measurement-source", choices=MEASUREMENT_SOURCES)
    parser.add_argument("--estimators", nargs="+", choices=TRACKERS, default=list(TRACKERS))
    parser.add_argument("--scan-policies", nargs="+", choices=POLICIES, default=list(POLICIES))
    parser.add_argument("--reference-counts", type=float, default=PhotonBudget.reference_counts,
                        help="Expected thin-path excess per 1 mg/m³ at 15 m per million pulses per bin")
    parser.add_argument("--background-cps", type=float, default=PhotonBudget.background_cps,
                        help="Combined asynchronous dark and sky count rate, summed over the full pulse period")
    parser.add_argument("--mass-extinction-m2-kg", type=float, default=PhotonBudget.mass_extinction_m2_kg)
    parser.add_argument("--photon-seed", type=int, default=20261125)
    parser.add_argument("--output-dir", type=Path,
                        default=HERE.parent / "simulation-runs" / "comparisons" / "photon-waterfalls")
    args = parser.parse_args()
    selections = {"estimators": tuple(dict.fromkeys(args.estimators)), "policies": tuple(dict.fromkeys(args.scan_policies))}
    budget = PhotonBudget(args.reference_counts, args.background_cps, args.mass_extinction_m2_kg)
    examples = [json.loads((HERE / filename).read_text()) for filename in GEOMETRIES.values()]
    rates = list(dict.fromkeys(args.pulse_rate_mhz or [None]))
    plots = []
    vmax = 1
    for rate in rates:
        folder = args.output_dir / f"{rate}MHz" if len(rates) > 1 else args.output_dir
        overrides = laser_overrides(rate, args.pulse_width_ns)
        if args.measurement_source is not None:
            overrides["measurement_source"] = args.measurement_source
        configs = [Experiment(**(example | overrides)) for example in examples]
        counts, times, ranges = run_waterfalls(folder, configs, budget, args.photon_seed, **selections)
        vmax = max(vmax, int(counts.max(initial=0)))
        for geometry, cfg, raw in zip(GEOMETRIES, configs, counts):
            plots.append((folder, geometry, cfg, raw, times, ranges))
    for plot in plots:
        plot_waterfalls(*plot, budget=budget, vmax=vmax, **selections)


if __name__ == "__main__":
    main()
