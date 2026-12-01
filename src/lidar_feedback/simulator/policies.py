"""Crosswind aiming offsets about a tracker-supplied centroid prediction."""

import math
from dataclasses import dataclass
from typing import Callable


def sinusoidal_sweep(cfg, elapsed_s):
    phase = (elapsed_s % cfg.flank_period_s) / cfg.flank_period_s
    return 0.5 * cfg.flank_span_m * math.sin(2 * math.pi * phase)


@dataclass(frozen=True)
class ScanPolicy:
    label: str
    crosswind_offset: Callable | None = None


POLICIES = {
    "centroid": ScanPolicy("Centroid only"),
    "centroid_breadth": ScanPolicy("Centroid + breadth", sinusoidal_sweep),
}
