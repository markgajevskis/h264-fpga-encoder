# Copyright 2026 Mark Gajevskis
# SPDX-License-Identifier: Apache-2.0

"""Sparse luma levels, reconstruction and skip conversion."""

from pathlib import Path

import numpy as np
import pytest

from h264_model import encode_sequence
from h264_model.cli import main
from h264_model.deblocking import FilterData, deblock
from h264_model.intra_decision import Planes, Position
from h264_model.macroblock import drop_luma
from h264_model.mode_decision import Decision, InterDecision
from h264_model.quantisation import rescale
from h264_model.scan import LUMA, ZIGZAG
from h264_model.transform import inverse


@pytest.mark.parametrize(
    ("groups", "kept"),
    [
        ([[1]], []),
        ([[-1, 1]], []),
        ([[2]], [0]),
        ([[-1], [-2], [1]], [1]),
        ([[1], [-1], [1]], []),
        ([[1], [1], [-1], [1]], []),
        ([[1, -1, 1], [1]], []),
        ([[-1, 1], [1], [1, -1]], [0, 2]),
        ([[1], [], [], [-1, -1, 1, 1]], [3]),
        ([[], [1, 1], [], [-2]], [1, 3]),
    ],
)
def test_drop_luma(groups: list[list[int]], kept: list[int]) -> None:
    levels = np.zeros((4, 4, 4, 4), dtype=int)
    expected = np.zeros_like(levels)
    for q, group in enumerate(groups):
        for k, value in enumerate(group):
            i, j = LUMA[4 * q + k]
            levels[i, j, k, k] = value
            if q in kept:
                expected[i, j, k, k] = value
    drop_luma(levels)
    np.testing.assert_array_equal(levels, expected)


def _frames() -> list[Planes]:
    y = np.full((48, 64), 128, dtype=np.uint8)
    c = np.full((24, 32), 128, dtype=np.uint8)
    noisy = y.copy()
    for x in range(4):
        for i, j in LUMA[: x + 1]:
            noisy[4 * i : 4 * i + 4, 16 * x + 4 * j : 16 * x + 4 * j + 4] = 133
    return [(y, c, c), (noisy, c, c), (noisy, c, c)]


def test_reconstruct_from_scans(monkeypatch: pytest.MonkeyPatch) -> None:
    decide = InterDecision.decide
    seen = set()
    rebuilt = []
    counts = np.zeros((12, 16), dtype=int)
    vectors = [[None] * 4 for _ in range(3)]

    def check(self: InterDecision, pos: Position, qp: int) -> Decision:
        result = decide(self, pos, qp)
        mb = result.mb
        if pos.x == pos.y == 0:
            rebuilt.append(tuple(np.full_like(p, 128) for p in pos.source))
        vectors[pos.y][pos.x] = mb.mv
        assert mb.mv is not None
        pred = self.luma.block(16 * pos.x, 16 * pos.y, mb.mv)
        levels = np.zeros((16, 16), dtype=int)
        levels[:, ZIGZAG] = mb.luma.blocks
        residual = inverse(rescale(levels.reshape(16, 4, 4), qp))
        decoded = pred.copy()
        for k, (i, j) in enumerate(LUMA):
            decoded[4 * i : 4 * i + 4, 4 * j : 4 * j + 4] += residual[k]
        np.testing.assert_array_equal(mb.luma.decoded, decoded.clip(0, 255))
        seen.add((result.skip, sum(mb.luma.counts)))
        for k, (i, j) in enumerate(LUMA):
            counts[4 * pos.y + i, 4 * pos.x + j] = np.count_nonzero(levels[k])
        rebuilt[-1][0][pos.region(0)] = decoded.clip(0, 255)
        if pos.x == 3 and pos.y == 2:
            data = FilterData([[qp] * 4 for _ in range(3)], vectors, counts.tolist())
            deblock(rebuilt[-1], data)
        return result

    monkeypatch.setattr(InterDecision, "decide", check)
    result = encode_sequence(_frames(), drop=True)
    assert {(True, 0), (False, 4)} <= seen
    for actual, expected in zip(result.reconstruction[1:], rebuilt, strict=True):
        for plane, reference in zip(actual, expected, strict=True):
            np.testing.assert_array_equal(plane, reference)


def test_drop_option(tmp_path: Path) -> None:
    frames = _frames()
    plain = encode_sequence(frames, drop=False)
    assert plain.stream == encode_sequence(frames).stream
    result = encode_sequence(frames, drop=True)
    assert result.pictures[0] == plain.pictures[0]
    assert result.pictures[1] != plain.pictures[1]
    source, output = tmp_path / "input.yuv", tmp_path / "output.264"
    source.write_bytes(b"".join(p.tobytes() for frame in frames for p in frame))
    assert main(["--size", "64x48", "--drop", str(source), str(output)]) == 0
    assert output.read_bytes() == result.stream


def test_chroma_keeps_residual() -> None:
    gray, noisy, _ = _frames()
    y, cb, cr = noisy
    color = (y.copy(), cb + 10, cr - 10)
    color[0][:, 16:] = 128
    # The first macroblock has one luma level and a chroma residual.
    expected = encode_sequence([gray, (gray[0], color[1], color[2])])
    result = encode_sequence([gray, color], drop=True)
    assert result.stream == expected.stream
    assert result.stream != encode_sequence([gray, color]).stream
    for plane, reference in zip(result.reconstruction[1], expected.reconstruction[1], strict=True):
        np.testing.assert_array_equal(plane, reference)
    assert result.reconstruction[1][1][0, 0] > 128
    assert result.reconstruction[1][2][0, 0] < 128


def test_intra_levels_survive() -> None:
    gray = _frames()[0]
    gray[0][:4, :2] = 133
    gray[0][:4, 2:4] = 123
    frames = [gray, gray]
    plain = encode_sequence(frames, refresh_rows=3)
    result = encode_sequence(frames, refresh_rows=3, drop=True)
    assert result.stream == plain.stream
    assert result.reconstruction[0][0][0, 0] != 128
