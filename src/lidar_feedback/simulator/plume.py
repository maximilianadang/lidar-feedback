"""Mass-carrying Lagrangian parcels in an ENU wind."""

import numpy as np


class Plume:
    def __init__(self, cfg):
        self.cfg = cfg
        self.rng = np.random.default_rng(cfg.seed)
        count = cfg.parcels if cfg.has_release else 0
        self.mass_mg = cfg.mass_rate_mg_s * cfg.release_s / count if count else 0.0
        self.births = (np.arange(count) + 0.5) * (cfg.release_s / max(1, count))
        velocity = np.array(cfg.outlet_velocity_enu_m_s, dtype=float)
        axis = velocity / np.linalg.norm(velocity) if np.any(velocity) else np.array([1.0, 0.0, 0.0])
        ref = [0.0, 0.0, 1.0] if abs(axis[2]) < 0.9 else [1.0, 0.0, 0.0]
        u = np.cross(axis, ref)
        u /= np.linalg.norm(u)
        v = np.cross(axis, u)
        angle = self.rng.uniform(0, 2 * np.pi, count)
        radius = cfg.outlet_radius_m * np.sqrt(self.rng.random(count))
        self.positions = (
            cfg.source + (radius * np.cos(angle))[:, None] * u + (radius * np.sin(angle))[:, None] * v
        )
        self.alive = np.zeros(count, dtype=bool)
        self.wind = np.array(cfg.transport_velocity)
        self.excess = velocity - self.wind
        self.wind_samples = None
        if cfg.field_preview and cfg.field_preview.wind_samples:
            self.wind_samples = np.array(cfg.field_preview.wind_samples)
            self.velocities = np.broadcast_to(velocity, (count, 3)).copy()
        self.emitted = 0
        self.deposited = 0

    def advance(self, start, end):
        emitted = int(np.searchsorted(self.births, end, side="right"))
        self.alive[self.emitted : emitted] = True
        self.emitted = emitted
        ids = np.flatnonzero(self.alive)
        if not len(ids):
            return
        birth = self.births[ids]
        dt = (end - np.maximum(birth, start))[:, None]
        tau = self.cfg.entrainment_s
        decay = -np.expm1(-dt / tau)
        if self.wind_samples is None:
            age = np.maximum(start - birth, 0.0)[:, None]
            delta = self.wind * dt + self.excess * (tau * np.exp(-age / tau) * decay)
        else:
            i = np.searchsorted(self.wind_samples[:, 0], start, side="right") - 1
            if i >= 0:
                self.wind[:2] = self.wind_samples[i, 1:]
            excess = self.velocities[ids] - self.wind
            delta = self.wind * dt + tau * decay * excess
            self.velocities[ids] -= decay * excess
        if self.cfg.diffusivity_m2_s:
            delta += np.sqrt(2 * self.cfg.diffusivity_m2_s * dt) * self.rng.standard_normal(delta.shape)
        self.positions[ids] += delta
        grounded = ids[self.positions[ids, 2] <= 0]
        self.alive[grounded] = False
        self.deposited += len(grounded)

    @property
    def airborne(self):
        return self.positions[self.alive]
