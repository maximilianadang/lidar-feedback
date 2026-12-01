"""Select the range measurement available to the estimator at each mount tick."""

from typing import NamedTuple

import numpy as np

from .photon_counts import PhotonBudget, PhotonReceiver


class BeamReading(NamedTuple):
    concentration_mg_m3: np.ndarray
    weights: np.ndarray  # Excess signal used for centroid and breadth measurements.
    displayed: np.ndarray  # Raw counts or equivalent concentration.


class BeamSensor:
    def __init__(self, observation):
        self.observation = observation
        cfg = observation.cfg
        self.receiver = None
        self.threshold = cfg.track_threshold_mg_m3
        self.quantity = "Range-corrected equivalent dust concentration (mg/m³)"
        self.axis_label = "Dust (mg/m³)"
        self.history_bytes_per_gate = 4  # float32 concentration
        if cfg.measurement_source == "photons":
            self.receiver = PhotonReceiver(observation, PhotonBudget.from_config(cfg),
                                           np.random.default_rng(cfg.photon_seed))
            self.threshold = cfg.photon_threshold_counts
            self.quantity = "Detected counts per bin per exposure"
            self.axis_label = "Counts / bin"
            self.history_bytes_per_gate += 16  # float64 expectation and int64 raw count

    def read(self, positions, mass, ray, dt):
        concentration = self.observation.profile(positions, mass, ray)
        if self.receiver is None:
            return BeamReading(concentration, concentration, concentration)
        raw = self.receiver.expose(positions, mass, ray, dt)
        weights = np.maximum(raw - self.receiver.background, 0)
        return BeamReading(concentration, weights, raw)
