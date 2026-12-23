# Copyright 2026 Mark Gajevskis
# SPDX-License-Identifier: Apache-2.0

"""Sample arithmetic for transforms, prediction and loop filtering."""

import numpy as np
import pytest

from h264_model.deblocking import _filter
from h264_model.interpolation import Reference, chroma_block, half_planes
from h264_model.intra_prediction import Edges, predict4, selected4
from h264_model.motion_vectors import mvd_bits, predict, predictors
from h264_model.quantisation import chroma_qp, quantise, rescale, rescale_dc
from h264_model.transform import forward, hadamard, inverse


def test_transform_of_a_ramp_and_signed_shifts() -> None:
    coefficients = forward(np.arange(16).reshape(4, 4) - 4)
    assert coefficients.tolist() == [[56, -28, 0, -4], [-112, 0, 0, 0], [0] * 4, [-16, 0, 0, 0]]
    assert inverse(coefficients).tolist() == [[-1] * 4, [0, 0, 0, 1], [1, 1, 2, 2], [2, 3, 3, 3]]
    assert quantise(coefficients, 10, True).tolist() == [[7, -2, 0, 0], [-9, 0, 0, 0], [0] * 4, [-1, 0, 0, 0]]


@pytest.mark.parametrize("n", [2, 4])
def test_hadamard_of_constant_dc(n: int) -> None:
    result = hadamard(np.full((n, n), -5))
    assert result[0, 0] == -5 * n * n
    assert np.count_nonzero(result) == 1


def test_intra_has_a_smaller_dead_zone() -> None:
    coeff = np.zeros((4, 4), int)
    coeff[0, 0] = 6
    assert quantise(coeff, 10, True)[0, 0] == 1
    assert quantise(coeff, 10, False)[0, 0] == 0
    assert rescale(np.ones((4, 4), int), 12)[:2, :2].tolist() == [[40, 52], [52, 64]]


@pytest.mark.parametrize(
    ("qp", "luma", "chroma"), [(10, -24, -48), (11, -27, -54), (12, -30, -60), (30, -240, -480)]
)
def test_dc_scaling(qp: int, luma: int, chroma: int) -> None:
    assert np.all(rescale_dc(np.full((4, 4), -3), qp) == luma)
    assert np.all(rescale_dc(np.full((2, 2), -3), qp) == chroma)


def test_chroma_qp_curve() -> None:
    assert [chroma_qp(q) for q in (10, 29, 30, 31, 34, 51)] == [10, 29, 29, 30, 32, 39]


def test_all_nine_intra_modes() -> None:
    ring = np.array([44, 99, 62, 35, 68, 13, 87, 105, 19, 177, 122, 134, 225])
    expected = [
        [13, 87, 105, 19] * 4,
        [35] * 4 + [62] * 4 + [99] * 4 + [44] * 4,
        [58] * 16,
        [73, 79, 80, 124, 79, 80, 124, 139, 80, 124, 139, 154, 124, 139, 154, 202],
        [46, 45, 73, 79, 50, 46, 45, 73, 65, 50, 46, 45, 76, 65, 50, 46],
        [41, 50, 96, 62, 46, 45, 73, 79, 50, 41, 50, 96, 65, 46, 45, 73],
        [52, 46, 45, 73, 49, 50, 52, 46, 81, 65, 49, 50, 72, 76, 81, 65],
        [50, 96, 62, 98, 73, 79, 80, 124, 96, 62, 98, 150, 79, 80, 124, 139],
        [49, 65, 81, 76, 81, 76, 72, 58, 72, 58, 44, 44, 44, 44, 44, 44],
    ]
    available = np.array([True])
    assert predict4(ring[None, :], available, available)[0].tolist() == expected
    for mode, samples in enumerate(expected):
        assert selected4(ring, mode, True, True).ravel().tolist() == samples


def test_chroma_dc_uses_only_the_nearer_edge_off_diagonal() -> None:
    edges = Edges(np.array([8] * 4 + [24] * 4), np.array([16] * 4 + [40] * 4), 0, True, True)
    assert edges.chroma(0)[::4, ::4].tolist() == [[12, 24], [40, 32]]


def test_fractional_luma_and_chroma_at_the_left_border() -> None:
    plane = np.fromfunction(lambda i, j: (i * i + 17 * j + 3 * i * j) % 256, (16, 16)).astype(np.uint8)
    ref = Reference(plane)
    values = [[ref.block(0, 0, (dx, dy))[5, 7] for dx in range(4)] for dy in range(4)]
    assert values == [[249, 193, 137, 81], [193, 137, 92, 74], [137, 92, 47, 29], [81, 74, 29, 11]]
    # At (-1/2, 5), clause 8.4.2 repeats column zero for the first four taps.
    # (25 - 5*25 + 20*25 + 20*25 - 5*57 + 89 + 16) >> 5 = 22.
    assert ref.block(0, 0, (-2, 0))[5, 0] == 22
    assert chroma_block(plane, 0, 0, (-1, 5))[0, :4].tolist() == [1, 17, 36, 55]


def test_narrow_samples_and_dc_levels() -> None:
    planes = half_planes(np.full((6, 6), 255, dtype=np.uint8))
    assert all(p[0, 0] == 255 for p in planes)
    assert np.all(rescale_dc(np.full((2, 2), -3, dtype=np.int8), 30) == -480)


def test_vector_medians_and_unique_reference() -> None:
    assert predict(None, (-3, 4), None) == (-3, 4)
    assert predict((7, 3), (-4, 8), (1, 12)) == (1, 8)
    assert mvd_bits((3, 4), (3, 3)) == 4


def test_search_can_use_a_vector_discarded_by_intra() -> None:
    pred = predictors([[None, (8, 4)], [None, None]], 1, 1, (2, 6))
    assert pred.coded == pred.skip == (8, 4)
    assert pred.search == (2, 4)


@pytest.mark.parametrize(
    ("strength", "expected"), [(3, [10, 12, 15, 18, 20, 21, 24, 25]), (4, [10, 14, 16, 17, 20, 21, 23, 25])]
)
def test_luma_edge_filter(strength: int, expected: list[int]) -> None:
    line = np.array([10, 12, 14, 16, 22, 23, 24, 25], np.uint8)
    _filter(line, strength, 30, False)
    assert line.tolist() == expected
