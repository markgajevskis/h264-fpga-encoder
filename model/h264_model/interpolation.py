# Copyright 2026 Mark Gajevskis
# SPDX-License-Identifier: Apache-2.0

"""Fractional sample prediction with edge replication (H.264 clause 8.4.2)."""

from collections.abc import Sequence

import numpy as np

_G, _B, _H, _J = range(4)

# Table 8-12 by (xFrac, yFrac): one plane, or the rounded-up average of two.
# An operand is (plane, row offset, column offset): G one column right is H,
# The other offsets select the neighbouring half samples.
_QPEL: dict[tuple[int, int], tuple[tuple[int, int, int], ...]] = {
    (0, 0): ((_G, 0, 0),),  # G
    (1, 0): ((_G, 0, 0), (_B, 0, 0)),  # a = (G + b + 1) >> 1
    (2, 0): ((_B, 0, 0),),  # b
    (3, 0): ((_G, 0, 1), (_B, 0, 0)),  # c = (H + b + 1) >> 1
    (0, 1): ((_G, 0, 0), (_H, 0, 0)),  # d = (G + h + 1) >> 1
    (1, 1): ((_B, 0, 0), (_H, 0, 0)),  # e = (b + h + 1) >> 1
    (2, 1): ((_B, 0, 0), (_J, 0, 0)),  # f = (b + j + 1) >> 1
    (3, 1): ((_B, 0, 0), (_H, 0, 1)),  # g = (b + m + 1) >> 1
    (0, 2): ((_H, 0, 0),),  # h
    (1, 2): ((_H, 0, 0), (_J, 0, 0)),  # i = (h + j + 1) >> 1
    (2, 2): ((_J, 0, 0),),  # j
    (3, 2): ((_J, 0, 0), (_H, 0, 1)),  # k = (j + m + 1) >> 1
    (0, 3): ((_G, 1, 0), (_H, 0, 0)),  # n = (M + h + 1) >> 1
    (1, 3): ((_H, 0, 0), (_B, 1, 0)),  # p = (h + s + 1) >> 1
    (2, 3): ((_J, 0, 0), (_B, 1, 0)),  # q = (j + s + 1) >> 1
    (3, 3): ((_H, 0, 1), (_B, 1, 0)),  # r = (m + s + 1) >> 1
}


def _six_tap_rows(g: np.ndarray) -> np.ndarray:
    return g[:, :-5] - 5 * g[:, 1:-4] + 20 * g[:, 2:-3] + 20 * g[:, 3:-2] - 5 * g[:, 4:-1] + g[:, 5:]


def _six_tap_cols(g: np.ndarray) -> np.ndarray:
    return g[:-5] - 5 * g[1:-4] + 20 * g[2:-3] + 20 * g[3:-2] - 5 * g[4:-1] + g[5:]


def half_planes(g: np.ndarray) -> tuple[np.ndarray, ...]:
    """Filter the diagonal from unrounded horizontal coefficients."""
    g = np.asarray(g, dtype=np.int32)
    b1 = _six_tap_rows(g)
    h1 = _six_tap_cols(g)
    j1 = _six_tap_cols(b1)
    integer = g[2:-3, 2:-3]
    b = np.clip((b1[2:-3] + 16) >> 5, 0, 255)
    h = np.clip((h1[:, 2:-3] + 16) >> 5, 0, 255)
    j = np.clip((j1 + 512) >> 10, 0, 255)
    return (integer, b, h, j)


def _qpel_block(planes: Sequence[np.ndarray], r: int, c: int, frac: tuple[int, int]) -> np.ndarray:
    ops = _QPEL[frac]
    p, dr, dc = ops[0]
    first = planes[p][r + dr : r + dr + 16, c + dc : c + dc + 16]
    if len(ops) == 1:
        return first
    p, dr, dc = ops[1]
    second = planes[p][r + dr : r + dr + 16, c + dc : c + dc + 16]
    return (first + second + 1) >> 1


def chroma_block(plane: np.ndarray, x: int, y: int, mv_qpel: tuple[int, int]) -> np.ndarray:
    """Bilinearly interpolate 8x8 chroma at eighth-sample positions."""
    dx, dy = mv_qpel
    fx, fy = dx % 8, dy % 8
    rows = np.clip(np.arange(9) + y + dy // 8, 0, plane.shape[0] - 1)
    cols = np.clip(np.arange(9) + x + dx // 8, 0, plane.shape[1] - 1)
    samples = plane[np.ix_(rows, cols)].astype(np.int32)
    horizontal = (8 - fx) * samples[:, :-1] + fx * samples[:, 1:]
    return ((8 - fy) * horizontal[:-1] + fy * horizontal[1:] + 32) >> 6


# The search reaches 16 whole samples plus three quarters and an averaging neighbour.
MARGIN = 18


class Reference:
    """Share the four integer and half-sample planes across all searches."""

    def __init__(self, luma: np.ndarray) -> None:
        padded = np.pad(luma.astype(np.int32), ((MARGIN + 2, MARGIN + 3),) * 2, mode="edge")
        self.planes = tuple(p.astype(np.int16) for p in half_planes(padded))

    def block(self, x: int, y: int, mv: tuple[int, int]) -> np.ndarray:
        """Return a 16x16 predictor for a quarter-sample motion vector."""
        dx, dy = mv
        return _qpel_block(self.planes, y + MARGIN + dy // 4, x + MARGIN + dx // 4, (dx % 4, dy % 4))
