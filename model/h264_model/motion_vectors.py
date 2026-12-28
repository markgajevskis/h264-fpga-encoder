# Copyright 2026 Mark Gajevskis
# SPDX-License-Identifier: Apache-2.0

"""Motion vector prediction for a single list 0 reference (H.264 clause 8.4.1)."""

from dataclasses import dataclass

from .bitstream import signed_code

# (horizontal, vertical) in quarter luma samples. None marks an intra macroblock,
# while (0, 0) predicts from the same position in the reference picture.
Vector = tuple[int, int]
ZERO = (0, 0)


def _length(value: int) -> int:
    return 2 * (signed_code(value) + 1).bit_length() - 1


def mvd_bits(mv: Vector, predictor: Vector) -> int:
    """Count the two signed Exp-Golomb codes for a vector difference."""
    return _length(mv[0] - predictor[0]) + _length(mv[1] - predictor[1])


def predict(left: Vector | None, top: Vector | None, diagonal: Vector | None) -> Vector:
    """Use a unique reference match or the component medians. None denotes no match."""
    matches = [v for v in (left, top, diagonal) if v is not None]
    if len(matches) == 1:
        return matches[0]
    a, b, c = left or ZERO, top or ZERO, diagonal or ZERO
    return sorted((a[0], b[0], c[0]))[1], sorted((a[1], b[1], c[1]))[1]


@dataclass
class Predictors:
    """Vectors for the bitstream, the hardware search and P_Skip."""

    coded: Vector
    search: Vector
    skip: Vector


def predictors(
    grid: list[list[Vector | None]], x: int, y: int, searched: Vector, slice_start: bool = False
) -> Predictors:
    """Use the left search result even if that macroblock finally codes as intra."""
    above = y > 0 and not slice_start
    left = grid[y][x - 1] if x else None
    top = grid[y - 1][x] if above else None
    diagonal = None
    if above and x + 1 < len(grid[y]):
        diagonal = grid[y - 1][x + 1]
    elif above and x:
        diagonal = grid[y - 1][x - 1]
    coded = predict(left, top, diagonal)
    search = predict(searched, top, diagonal) if x else coded
    skip = ZERO if not x or not above or left == ZERO or top == ZERO else coded
    return Predictors(coded, search, skip)
