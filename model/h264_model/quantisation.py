# Copyright 2026 Mark Gajevskis
# SPDX-License-Identifier: Apache-2.0

"""QP scaling and inverse scaling (H.264 clause 8.5 and table 8-15)."""

import numpy as np

_MF: dict[int, tuple[int, int, int]] = {
    0: (13107, 8066, 5243),
    1: (11916, 7490, 4660),
    2: (10082, 6554, 4194),
    3: (9362, 5825, 3647),
    4: (8192, 5243, 3355),
    5: (7282, 4559, 2893),
}
_V: dict[int, tuple[int, int, int]] = {
    0: (10, 13, 16),
    1: (11, 14, 18),
    2: (13, 16, 20),
    3: (14, 18, 23),
    4: (16, 20, 25),
    5: (18, 23, 29),
}
# Table 8-15 from QP 30 to 51
_CHROMA_QP = (29, 30, 31, 32, 32, 33, 34, 34, 35, 35, 36, 36, 37, 37, 37, 38, 38, 38, 39, 39, 39, 39)


def limit_chroma_qp_offset(qp: int, offset: int) -> int:
    """Keep chroma QP at least 4 for Baseline level coding. The input QP is already limited."""
    return min(12, max(-12, 4 - qp, offset))


def chroma_qp(qp: int, offset: int = 0) -> int:
    """Clip the index before applying table 8-15 (clause 8.5.8)."""
    index = min(51, max(0, qp + offset))
    return index if index < 30 else _CHROMA_QP[index - 30]


def _matrix(values: tuple[int, int, int]) -> np.ndarray:
    a, b, c = values
    return np.tile([[a, b], [b, c]], (2, 2))


_FACTORS = tuple(_matrix(row) for row in _MF.values())
_SCALES = tuple(_matrix(row) for row in _V.values())


def quantise(coeff: np.ndarray, qp: int, intra: bool, dc: bool = False) -> np.ndarray:
    """Use a one-third intra or one-sixth inter rounding offset.

    The separate DC transform doubles the divisor and the rounding offset.
    """
    shift = 15 + qp // 6 + int(dc)
    offset = ((1 << (15 + qp // 6)) // (3 if intra else 6)) << int(dc)
    factor = _MF[qp % 6][0] if dc else _FACTORS[qp % 6]
    magnitude = (np.abs(coeff) * factor + offset) >> shift
    return np.where(coeff < 0, -magnitude, magnitude)


def rescale(levels: np.ndarray, qp: int) -> np.ndarray:
    """Restore the 4x4 coefficients for the inverse transform."""
    return (levels * _SCALES[qp % 6]) << (qp // 6)


def rescale_dc(dc: np.ndarray, qp: int) -> np.ndarray:
    """Scale inverse Hadamard outputs, rounding luma at QP 10 and 11."""
    dc = np.asarray(dc, dtype=np.int64)
    scaled = (dc * _V[qp % 6][0]) << (qp // 6)
    return (scaled + 2) >> 2 if len(dc) == 4 else scaled >> 1
