# Copyright 2026 Mark Gajevskis
# SPDX-License-Identifier: Apache-2.0

"""Integer residual transforms (H.264 clause 8.5)."""

import numpy as np

_CF = np.array([[1, 1, 1, 1], [2, 1, -1, -2], [1, -1, -1, 1], [1, -2, 2, -1]], dtype=np.int64)
_H4 = np.array([[1, 1, 1, 1], [1, 1, -1, -1], [1, -1, -1, 1], [1, -1, 1, -1]], dtype=np.int64)
_H2 = np.array([[1, 1], [1, -1]], dtype=np.int64)


def forward(blocks: np.ndarray) -> np.ndarray:
    """Apply the separable forward transform to the final two axes."""
    return _CF @ blocks @ _CF.T


def hadamard(dc: np.ndarray) -> np.ndarray:
    """Mix the DC coefficients of a luma or chroma macroblock."""
    matrix = _H4 if len(dc) == 4 else _H2
    return matrix @ dc @ matrix.T


def _butterfly(samples: np.ndarray) -> np.ndarray:
    a, b, c, d = samples
    even_sum, even_diff = a + c, a - c
    odd_diff, odd_sum = (b >> 1) - d, b + (d >> 1)
    return np.array([even_sum + odd_sum, even_diff + odd_diff, even_diff - odd_diff, even_sum - odd_sum])


def inverse(blocks: np.ndarray) -> np.ndarray:
    """Invert rows then columns. The shifts on odd terms round toward minus infinity."""
    rows = _butterfly(blocks.T)
    columns = _butterfly(rows.swapaxes(0, 1))
    return (columns.swapaxes(0, 1).T + 32) >> 6
