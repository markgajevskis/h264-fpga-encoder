# Copyright 2026 Mark Gajevskis
# SPDX-License-Identifier: Apache-2.0

"""In-loop deblocking of reconstructed pictures (H.264 clause 8.7)."""

from dataclasses import dataclass

import numpy as np

from .intra_decision import Planes
from .motion_vectors import Vector
from .quantisation import chroma_qp
from .rows import Row

# Tables 8-16 and 8-17, indexed by the QP of the edge: alpha and beta offsets are zero.
# fmt: off
_ALPHA = [
      0,   0,   0,   0,   0,   0,   0,   0,   0,   0,   0,   0,   0,  # QP 0 to 12
      0,   0,   0,   4,   4,   5,   6,   7,   8,   9,  10,  12,  13,  # QP 13 to 25
     15,  17,  20,  22,  25,  28,  32,  36,  40,  45,  50,  56,  63,  # QP 26 to 38
     71,  80,  90, 101, 113, 127, 144, 162, 182, 203, 226, 255, 255,  # QP 39 to 51
]
_BETA = [
     0,  0,  0,  0,  0,  0,  0,  0,  0,  0,  0,  0,  0,  # QP 0 to 12
     0,  0,  0,  2,  2,  2,  3,  3,  3,  3,  4,  4,  4,  # QP 13 to 25
     6,  6,  7,  7,  8,  8,  9,  9, 10, 10, 11, 11, 12,  # QP 26 to 38
    12, 13, 13, 14, 14, 15, 15, 16, 16, 17, 17, 18, 18,  # QP 39 to 51
]
_TC0 = [  # for bS 1, 2 and 3
    [ 0,  0,  0], [ 0,  0,  0], [ 0,  0,  0], [ 0,  0,  0],  # QP 0 to 3
    [ 0,  0,  0], [ 0,  0,  0], [ 0,  0,  0], [ 0,  0,  0],  # QP 4 to 7
    [ 0,  0,  0], [ 0,  0,  0], [ 0,  0,  0], [ 0,  0,  0],  # QP 8 to 11
    [ 0,  0,  0], [ 0,  0,  0], [ 0,  0,  0], [ 0,  0,  0],  # QP 12 to 15
    [ 0,  0,  0], [ 0,  0,  1], [ 0,  0,  1], [ 0,  0,  1],  # QP 16 to 19
    [ 0,  0,  1], [ 0,  1,  1], [ 0,  1,  1], [ 1,  1,  1],  # QP 20 to 23
    [ 1,  1,  1], [ 1,  1,  1], [ 1,  1,  1], [ 1,  1,  2],  # QP 24 to 27
    [ 1,  1,  2], [ 1,  1,  2], [ 1,  1,  2], [ 1,  2,  3],  # QP 28 to 31
    [ 1,  2,  3], [ 2,  2,  3], [ 2,  2,  4], [ 2,  3,  4],  # QP 32 to 35
    [ 2,  3,  4], [ 3,  3,  5], [ 3,  4,  6], [ 3,  4,  6],  # QP 36 to 39
    [ 4,  5,  7], [ 4,  5,  8], [ 4,  6,  9], [ 5,  7, 10],  # QP 40 to 43
    [ 6,  8, 11], [ 6,  8, 13], [ 7, 10, 14], [ 8, 11, 16],  # QP 44 to 47
    [ 9, 12, 18], [10, 13, 20], [11, 15, 23], [13, 17, 25],  # QP 48 to 51
]
# fmt: on
assert len(_ALPHA) == len(_BETA) == len(_TC0) == 52


@dataclass
class FilterData:
    """Per-macroblock QP and motion plus luma coefficient counts per 4x4 block."""

    qp: list[list[int]]
    vectors: list[list[Vector | None]]
    counts: list[list[int]]
    chroma_qp_offset: int = 0


def _clip(value: int, limit: int) -> int:
    return max(-limit, min(limit, value))


def _strong(p: list[int], q: list[int], wide: bool) -> list[int]:
    if not wide:
        return [(2 * p[1] + p[0] + q[1] + 2) >> 2]
    return [
        (p[2] + 2 * p[1] + 2 * p[0] + 2 * q[0] + q[1] + 4) >> 3,
        (p[2] + p[1] + p[0] + q[0] + 2) >> 2,
        (2 * p[3] + 3 * p[2] + p[1] + p[0] + q[0] + 4) >> 3,
    ]


def _filter(line: np.ndarray, strength: int, qp: int, chroma: bool) -> None:
    # p and q run outwards from the edge. Both sides use the original samples.
    values = line.tolist()
    p, q = values[3::-1], values[4:]
    alpha, beta = _ALPHA[qp], _BETA[qp]
    gap = abs(p[0] - q[0])
    if gap >= alpha or abs(p[1] - p[0]) >= beta or abs(q[1] - q[0]) >= beta:
        return
    smooth_p = not chroma and abs(p[2] - p[0]) < beta
    smooth_q = not chroma and abs(q[2] - q[0]) < beta
    if strength == 4:
        close = gap < (alpha >> 2) + 2
        a, b = _strong(p, q, close and smooth_p), _strong(q, p, close and smooth_q)
        line[4 - len(a) : 4] = a[::-1]
        line[4 : 4 + len(b)] = b
        return
    tc0 = _TC0[qp][strength - 1]
    limit = tc0 + (1 if chroma else smooth_p + smooth_q)
    delta = _clip((4 * (q[0] - p[0]) + p[1] - q[1] + 4) >> 3, limit)
    line[3] = max(0, min(255, p[0] + delta))
    line[4] = max(0, min(255, q[0] - delta))
    mid = (p[0] + q[0] + 1) >> 1
    if smooth_p:
        line[2] = p[1] + _clip((p[2] + mid - 2 * p[1]) >> 1, tc0)
    if smooth_q:
        line[5] = q[1] + _clip((q[2] + mid - 2 * q[1]) >> 1, tc0)


def _strength(data: FilterData, x: int, y: int, horizontal: bool) -> int:
    # Coordinates count 4x4 blocks. The q side owns the edge.
    px, py = x - int(not horizontal), y - int(horizontal)
    a = data.vectors[py // 4][px // 4]
    b = data.vectors[y // 4][x // 4]
    if a is None or b is None:
        return 3 if (y if horizontal else x) % 4 else 4
    if data.counts[y][x] or data.counts[py][px]:
        return 2
    return int(abs(a[0] - b[0]) >= 4 or abs(a[1] - b[1]) >= 4)


def _edges(
    planes: Planes, data: FilterData, x: int, y: int, horizontal: bool, unfiltered_top: bool = False
) -> None:
    for edge in range(4):
        if not edge and (unfiltered_top or not (y if horizontal else x)):
            continue
        other_x = x - int(not edge and not horizontal)
        other_y = y - int(not edge and horizontal)
        a, b = data.qp[other_y][other_x], data.qp[y][x]
        luma = (a + b + 1) >> 1
        offset = data.chroma_qp_offset
        chroma = (chroma_qp(a, offset) + chroma_qp(b, offset) + 1) >> 1
        for segment in range(4):
            col = 4 * x + (segment if horizontal else edge)
            row = 4 * y + (edge if horizontal else segment)
            strength = _strength(data, col, row, horizontal)
            if not strength:
                continue
            across, along = (row, col) if horizontal else (col, row)
            for i, plane in enumerate(planes):
                if i and edge % 2:
                    break
                qp = chroma if i else luma
                if _ALPHA[qp]:
                    step = 2 if i else 4
                    start = across * step - 4
                    for j in range(along * step, (along + 1) * step):
                        _filter(plane[j, start : start + 8], strength, qp, bool(i))


def deblock(planes: Planes, data: FilterData, rows: list[Row] | None = None) -> None:
    """Filter vertical then horizontal edges of each macroblock in raster order."""
    transposed = planes[0].T, planes[1].T, planes[2].T
    for y, row in enumerate(data.qp):
        unfiltered = rows is not None and rows[y].unfiltered_top
        for x in range(len(row)):
            _edges(planes, data, x, y, False)
            _edges(transposed, data, x, y, True, unfiltered)
