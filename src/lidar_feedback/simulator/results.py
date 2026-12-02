"""Scientific outputs from the same time samples displayed in the instrument view."""

import csv
import json
from dataclasses import asdict, fields
from pathlib import Path
from tempfile import TemporaryDirectory
from threading import Lock
from zipfile import ZIP_DEFLATED, ZipFile

import numpy as np
from matplotlib import colormaps
from matplotlib.backends.backend_agg import FigureCanvasAgg
from matplotlib.figure import Figure

from .config import GATE_M
from .model import Sample
from .mount import ASTROMOUNT_REV

FIGURES = {
    "section.png": "Plume cross-section",
    "waterfall.png": "Range–time return",
    "motion.png": "Mount tracking",
    "tracking.png": "Plume following",
}
FILES = (*FIGURES, "telemetry.csv", "fields.npz", "config.json", "summary.json")
_plot_lock = Lock()  # Matplotlib's render/font state is shared across request threads.


def _figure(size):
    fig = Figure(figsize=size, layout="constrained")
    FigureCanvasAgg(fig)
    return fig


def _plot(sim, directory, measured, waterfall, centers, centroids, covariances):
    obs = sim.obs
    times = np.array([s.time_s for s in sim.samples])
    extent = sim.metadata()["extent"]
    truth = obs.truth_integral / max(sim.t, sim.period)
    cmap = colormaps["viridis"].with_extremes(bad="#e2e6e8")
    vmax = max(np.max(truth), np.max(measured, where=np.isfinite(measured), initial=0), 1e-9)
    fig = _figure((10, 4.5))
    panels = fig.subplots(1, 2, sharex=True, sharey=True)
    for ax, data, title in zip(
        panels, [truth, measured], ["Particle slab · time mean", "Modeled beam concentration · visited cells"]
    ):
        im = ax.imshow(
            data,
            origin="lower",
            extent=extent,
            vmin=0,
            vmax=vmax,
            cmap=cmap,
            interpolation="nearest",
            aspect="equal",
        )
        across = "Across scan plane (m)" if sim.cfg.mode == "bowtie" else "Crosswind distance (m)"
        ax.set(xlabel=across, title=title)
    section_title = (
        "Section through estimated plume center"
        if sim.scan.track
        else f"Section {sim.cfg.section_m:g} m downwind"
    )
    panels[0].set_ylabel("Height relative to section center (m)")
    fig.colorbar(im, ax=panels, label="Dust concentration (mg/m³)", shrink=0.8)
    fig.suptitle(
        f"{section_title} · {sim.cfg.slab_m:g} m slab\n"
        f"{sim.t:.1f} s acquisition · gray cells were unsampled"
    )
    fig.savefig(directory / "section.png", dpi=160)

    fig = _figure((9, 4.8))
    ax = fig.subplots()
    photons = sim.sensor.receiver is not None
    count = min(len(obs.ranges), max(2, int(np.ceil(sim.metadata()["display_range_m"] / GATE_M))))
    peak_by_gate = waterfall.max(axis=0, initial=0)
    signal_gates = np.flatnonzero(peak_by_gate > peak_by_gate.max() * 1e-4)
    if signal_gates.size:
        count = max(count, int(signal_gates[-1]) + 1)
    if len(waterfall):
        start, end = (0, times[-1]) if photons else (-0.5 * sim.period, times[-1] + 0.5 * sim.period)
        im = ax.imshow(waterfall[:, :count].T, extent=[start, end, 0, count * GATE_M],
                       origin="lower", aspect="auto", interpolation="nearest", cmap="magma",
                       vmin=0, vmax=max(1e-9, float(peak_by_gate[:count].max())))
        fig.colorbar(im, ax=ax, label=sim.sensor.quantity)
    else:
        ax.text(0.5, 0.5, "No completed photon exposure", transform=ax.transAxes, ha="center")
    ranges = np.array([s.section_apparent_range_m for s in sim.samples], dtype=float)
    # Break the section trace when it wraps to the next pulse.
    wraps = np.abs(np.diff(ranges)) > sim.cfg.unambiguous_range_m / 2
    ranges[(ranges < 0) | (ranges > count * GATE_M)] = np.nan
    ranges[np.flatnonzero(wraps) + 1] = np.nan
    ax.plot(times, ranges, color="cyan", lw=1.2, ls="--", label="Section at apparent range")
    if sim.scan.track:
        ax.plot(
            times,
            [s.return_range_m for s in sim.samples],
            ".",
            c="white",
            ms=2,
            label="Accepted range update",
        )
    ax.set(
        xlabel="Simulation time (s)",
        ylabel="Apparent one-way range (m)",
        title=f"{'Detected photons' if photons else 'Range-corrected dust return'} · {sim.cfg.pulse_rate_hz / 1e6:g} MHz"
        f" · {sim.cfg.pulse_width_ns:g} ns FWHM"
        f" · {sim.cfg.unambiguous_range_m:.2f} m unambiguous",
    )
    ax.set_ylim(0, count * GATE_M)
    ax.legend(loc="upper right")
    fig.savefig(directory / "waterfall.png", dpi=160)

    fig = _figure((9, 7))
    axes = fig.subplots(3, 1, sharex=True)
    for ax, label, target, actual in zip(
        axes,
        ["Azimuth (°)", "Elevation (°)"],
        ["target_az_deg", "target_el_deg"],
        ["actual_az_deg", "actual_el_deg"],
    ):
        ax.plot(times, [getattr(s, target) for s in sim.samples], "--", c="#a7551b", label="Commanded")
        ax.plot(times, [getattr(s, actual) for s in sim.samples], c="#076b7a", label="Achieved")
        ax.set_ylabel(label)
    axes[0].legend(ncols=2)
    axes[0].set_title(f"Baseline-relative AM5N pointing · {sim.mount_state} at {sim.mount_end:.1f} s")
    for attr, label, color in [
        ("lower_rate_deg_s", "Lower joint", "#24658a"),
        ("upper_rate_deg_s", "Upper joint", "#96512a"),
    ]:
        axes[2].plot(times, [getattr(s, attr) for s in sim.samples], label=label, c=color)
    axes[2].legend(ncols=2)
    axes[2].set(xlabel="Simulation time (s)", ylabel="Joint rate (°/s)")
    for ax in axes:
        ax.grid(alpha=0.18)
        ax.axvline(sim.scan.duration, c="#45535b", ls=":", lw=1)
    fig.savefig(directory / "motion.png", dpi=160)

    if sim.scan.track:
        fig = _figure((9, 7.6))
        upper, lower, breadth = fig.subplots(3, 1, sharex=True)
        upper.plot(
            times,
            (centroids - sim.scan.source) @ sim.scan.normal,
            c="#b35e30",
            lw=2.5,
            label="Airborne mass centroid",
        )
        downwind = (centers - sim.scan.source) @ sim.scan.normal
        upper.plot(
            times,
            downwind,
            "--",
            c="#19697b",
            lw=1.7,
            label="Wind + range estimate",
        )
        if np.isfinite(covariances).any():
            variance = (covariances @ sim.scan.normal) @ sim.scan.normal
            sigma = np.sqrt(np.maximum(0, variance))
            upper.fill_between(
                times, downwind - sigma, downwind + sigma, color="#19697b", alpha=0.19,
                label="Estimated centroid ±1σ downwind",
            )
        upper.set(
            ylabel="Downwind from outlet (m)", title="Following the dust from release through drift"
        )
        upper.legend()
        miss = np.array([s.centroid_miss_m for s in sim.samples], dtype=float)
        lower.plot(times, miss, c="#345075", lw=1.5, label="Achieved beam to airborne centroid")
        accepted = np.array([s.return_range_m is not None for s in sim.samples])
        lower.plot(
            times[accepted], miss[accepted], ".", c="#248777", ms=2.5, label="Accepted range update"
        )
        lower.set(ylabel="Closest distance (m)", ylim=(0, None))
        widths = np.array([s.crosswind_fwhm_m for s in sim.samples], dtype=float)
        breadth.plot(times, [s.particle_crosswind_fwhm_m for s in sim.samples], c="#b35e30",
                     label="Particle density at centroid height")
        breadth.plot(times, widths, ".", ms=3, c="#19697b",
                     label=f"Achieved profiles ({np.isfinite(widths).sum()} resolved samples)")
        breadth.set(xlabel="Simulation time (s)", ylabel="Crosswind FWHM (m)", ylim=(0, None))
        for ax in (upper, lower, breadth):
            ax.grid(alpha=0.18)
            ax.axvline(sim.cfg.release_s, color="#58636a", ls=":", lw=1, label="Outlet closes")
        lower.legend()
        breadth.legend()
        fig.savefig(directory / "tracking.png", dpi=160)


def save_run(sim, destination: Path):
    """Publish a complete run directory in one rename, including a portable download."""
    if not sim.done:
        raise ValueError("Figures require a completed experiment.")
    destination.parent.mkdir(parents=True, exist_ok=True)
    with TemporaryDirectory(dir=destination.parent, prefix=".writing-") as tmp:
        path = Path(tmp)
        obs = sim.obs
        measured = np.full(obs.shape, np.nan)
        np.divide(obs.sample_sum, obs.sample_count, where=obs.sample_count > 0, out=measured)
        profiles = np.asarray(sim.profiles)
        waterfall = profiles
        photon_fields = {}
        receiver = sim.sensor.receiver
        if receiver is not None:
            expected, waterfall = receiver.arrays()
            photon_fields = {
                "raw_counts": waterfall,
                "expected_dust_counts": expected,
                "background_counts_per_bin": receiver.budget.background(sim.cfg.pulse_rate_hz * sim.period),
                "photon_exposure_edges_s": [s.time_s for s in sim.samples],
            }
        centers = np.array([(s.section_east_m, s.section_north_m, s.section_up_m) for s in sim.samples])
        centroids = np.array(
            [(s.centroid_east_m, s.centroid_north_m, s.centroid_up_m) for s in sim.samples], dtype=float
        )
        covariances = np.asarray(sim.covariances)
        final = sim.samples[-1]
        summary = {
            "duration_s": sim.t,
            "scheduled_sweep_s": sim.scan.duration,
            "mount_end_s": sim.mount_end,
            "mount_state": sim.mount_state,
            "sample_period_s": sim.period,
            "sample_count": len(sim.samples),
            "max_pointing_error_deg": max(s.angular_error_deg for s in sim.samples),
            "emitted_mg": final.emitted_mg,
            "airborne_mg": final.airborne_mg,
            "deposited_mg": final.deposited_mg,
            "sampled_cells": int(np.count_nonzero(obs.sample_count)),
            "section_cells": obs.sample_count.size,
            "pulse_rate_hz": sim.cfg.pulse_rate_hz,
            "unambiguous_range_m": sim.cfg.unambiguous_range_m,
            "recorded_range_m": obs.recorded_range_m,
            "recorded_range_bins": len(obs.ranges),
            "gate_width_m": GATE_M,
            "pulse_fwhm_m": sim.cfg.pulse_fwhm_m,
            "pulse_width_ns": sim.cfg.pulse_width_ns,
            "astromount_revision": ASTROMOUNT_REV,
            "measurement_source": sim.cfg.measurement_source,
            "return_quantity": sim.sensor.quantity,
            "section_frame": "plume center estimate" if sim.scan.track else "fixed downwind section",
        }
        if sim.scan.track:
            airborne = [s for s in sim.samples if s.centroid_miss_m is not None]
            policies = np.array([s.scan_policy for s in sim.samples])
            widths = np.array([s.crosswind_fwhm_m for s in sim.samples], dtype=float)
            truth_widths = np.array([s.particle_crosswind_fwhm_m for s in sim.samples], dtype=float)
            coverage = np.array([s.transect_coverage for s in sim.samples], dtype=float)
            summary["tracking"] = {
                "airborne_samples": len(airborne),
                "accepted_return_samples": sum(s.return_range_m is not None for s in airborne),
                "centroid_estimation_rms_m": (
                    float(np.sqrt(np.nanmean(np.sum((centers - centroids)**2, axis=1)))) if airborne else None
                ),
                "beam_to_centroid_rms_m": float(
                    np.sqrt(np.mean([s.centroid_miss_m**2 for s in airborne]))
                )
                if airborne
                else None,
                "outside_workspace_samples": sum(
                    s.mount_state == "outside workspace" for s in sim.samples
                ),
            }
            scores = {}
            for name in np.unique(policies):
                mask = (policies == name) & np.isfinite(centroids[:, 0])
                scored = mask & np.isfinite(widths) & np.isfinite(truth_widths)
                scores[str(name)] = {
                    "airborne_samples": int(mask.sum()),
                    "centroid_estimation_rms_m": (
                        float(np.sqrt(np.mean(np.sum((centers[mask] - centroids[mask])**2, axis=1))))
                        if mask.any() else None
                    ),
                    "width_resolved_samples": int(np.count_nonzero(mask & np.isfinite(widths))),
                    "width_scored_samples": int(scored.sum()),
                    "crosswind_fwhm_rmse_m": (
                        float(np.sqrt(np.mean((widths[scored] - truth_widths[scored])**2)))
                        if scored.any() else None
                    ),
                    "mean_transect_coverage": float(np.mean(coverage[mask])) if mask.any() else None,
                }
            summary["tracking"]["by_scan_policy"] = scores
        config = asdict(sim.cfg)
        config["estimator_switches"] = sim.estimator_switches
        config["scan_policy_switches"] = sim.scan_policy_switches
        for filename, data in [("config.json", config), ("summary.json", summary)]:
            (path / filename).write_text(
                json.dumps(data, indent=2, allow_nan=False) + "\n", encoding="utf-8"
            )
        with (path / "telemetry.csv").open("w", newline="", encoding="utf-8") as stream:
            writer = csv.DictWriter(stream, [f.name for f in fields(Sample)])
            writer.writeheader()
            writer.writerows(asdict(row) for row in sim.samples)
        np.savez_compressed(
            path / "fields.npz",
            time_s=[s.time_s for s in sim.samples],
            range_m=obs.ranges,
            unambiguous_range_m=sim.cfg.unambiguous_range_m,
            pulse_rate_hz=sim.cfg.pulse_rate_hz,
            pulse_width_ns=sim.cfg.pulse_width_ns,
            profile_mg_m3=profiles,
            measurement_source=sim.cfg.measurement_source,
            crosswind_edges_m=obs.x_edges,
            height_edges_m=obs.z_edges,
            section_center_enu_m=centers,
            airborne_centroid_enu_m=centroids,
            centroid_covariance_enu_m2=covariances,
            crosswind_unit_enu=sim.scan.cross,
            slab_mean_mg_m3=obs.truth_integral / max(sim.t, sim.period),
            sampled_mean_mg_m3=measured,
            samples_per_cell=obs.sample_count,
            **photon_fields,
        )
        with _plot_lock:
            _plot(sim, path, measured, waterfall, centers, centroids, covariances)
        with ZipFile(path / "results.zip", "w", ZIP_DEFLATED) as archive:
            for name in FILES:
                if name != "tracking.png" or sim.scan.track:
                    archive.write(path / name, name)
        path.rename(destination)
    return destination
