# Copyright 2026 Mark Gajevskis
# SPDX-License-Identifier: Apache-2.0

"""Whole, half and quarter sample search for a 16x16 partition."""

import numpy as np
from numpy.lib.stride_tricks import sliding_window_view

from .interpolation import MARGIN, Reference
from .motion_vectors import Vector, mvd_bits

# Empirical cost in luma SAD units per motion or mode bit, indexed by QP.
# fmt: off
WEIGHT: tuple[int, ...] = (
     1,  1,  1,  1,  1,  1,  1,  1,  1,  1,  1,  1,  1,  # QP 0 to 12
     1,  1,  1,  2,  2,  2,  2,  3,  3,  3,  4,  4,  4,  # QP 13 to 25
     5,  6,  6,  7,  8,  9, 10, 11, 13, 14, 16, 18, 20,  # QP 26 to 38
    23, 25, 29, 32, 36, 40, 45, 51, 57, 64, 72, 81, 91,  # QP 39 to 51
)
# fmt: on


def _finalists(ref: Reference, x: int, y: int, source: np.ndarray) -> list[Vector]:
    # The first pass samples every second row and column. Ties follow raster order.
    top, left = y + MARGIN - 4, x + MARGIN - 16
    region = ref.planes[0][top : top + 24, left : left + 48]
    windows = sliding_window_view(region, (16, 16))
    sad = np.abs(windows[:, :, ::2, ::2] - source[::2, ::2]).sum(axis=(2, 3))
    # Zero always enters the final round and must leave four other places free.
    sad[4, 16] = 64 * 255 + 1
    best = np.argsort(sad, axis=None, kind="stable")[:4].tolist()
    return [(0, 0)] + [(4 * (i % 33 - 16), 4 * (i // 33 - 4)) for i in best]


def search(
    ref: Reference, x: int, y: int, source: np.ndarray, predictor: Vector, weight: int, limit_mv: bool = False
) -> tuple[Vector, int]:
    """Score zero and four finalists, then refine twice. The first minimum wins."""
    candidates = _finalists(ref, x, y, source)
    best_cost = 1 << 30
    best = (0, 0)
    best_sad = 0
    for step in (0, 2, 1):
        if step:
            candidates = [
                (best[0] + dx * step, best[1] + dy * step)
                for dy in (-1, 0, 1)
                for dx in (-1, 0, 1)
                if dx or dy
            ]
        for mv in candidates:
            # Fractional vertical positions need three more lines below the integer position.
            v = mv[1]
            if limit_mv and not (v < -8 or (v <= 0 and v % 4 == 0)):
                continue
            sad = int(np.abs(ref.block(x, y, mv) - source).sum())
            cost = sad + weight * mvd_bits(mv, predictor)
            if cost < best_cost:
                best, best_sad, best_cost = mv, sad, cost
    return best, best_sad
