# Copyright 2026 Mark Gajevskis
# SPDX-License-Identifier: Apache-2.0

"""Slice headers, neighbour availability and exact recovery points."""

from dataclasses import replace
from pathlib import Path

import numpy as np
import pytest

from h264_model import (
    PictureRequest,
    RateSettings,
    encode_pictures,
    encode_sequence,
    payback_settings,
    picture_requests,
    rate_settings,
)
from h264_model.cli import main
from h264_model.interpolation import Reference
from h264_model.intra_decision import Planes, Position
from h264_model.mode_decision import InterDecision, intra
from h264_model.motion_search import search
from h264_model.motion_vectors import ZERO, predictors
from h264_model.parameter_sets import pps
from h264_model.rows import PictureRows, Row
from h264_model.video import video_requests


def _gray(rows: int = 7) -> Planes:
    plane = np.full((16 * rows, 64), 128, np.uint8)
    return plane, plane[::2, ::2], plane[::2, ::2]


def _units(picture: bytes) -> list[bytes]:
    start = b"\x00\x00\x00\x01"
    assert picture.startswith(start)
    units = picture.split(start)[1:]
    assert all(unit and b"\x00\x00\x01" not in unit for unit in units)
    return [unit.replace(b"\x00\x00\x03", b"\x00\x00") for unit in units]


class _Bits:
    def __init__(self, data: bytes) -> None:
        self.bits = "".join(f"{byte:08b}" for byte in data)

    def read(self, n: int) -> int:
        assert len(self.bits) >= n
        word, self.bits = self.bits[:n], self.bits[n:]
        return int(word, 2)

    def ue(self) -> int:
        zeros = self.bits.index("1")
        return self.read(2 * zeros + 1) - 1

    def se(self) -> int:
        code = self.ue()
        return (code + 1) // 2 if code % 2 else -(code // 2)

    def padding(self) -> None:
        assert 1 <= len(self.bits) <= 8
        assert self.bits == "1".ljust(len(self.bits), "0")


@pytest.mark.parametrize("qp", [10, 16, 26, 30, 51])
def test_pps_chroma_offset(qp: int) -> None:
    for offset in range(-12, 13):
        (unit,) = _units(pps(qp, offset))
        assert unit[0] == 0x68
        bits = _Bits(unit[1:])
        assert bits.ue() == bits.ue() == 0
        assert bits.read(2) == 0
        assert bits.ue() == bits.ue() == bits.ue() == 0
        assert bits.read(3) == 0
        assert bits.se() == qp - 26
        assert bits.se() == 0
        assert bits.se() == offset
        assert bits.read(3) == 0b100
        bits.padding()


def _header(unit: bytes, req: PictureRequest, row: int, idc: int = 0, delta: int = 0) -> _Bits:
    assert unit[0] == (0x41 if req.frame_is_p else 0x65)
    bits = _Bits(unit[1:])
    assert bits.ue() == row * 4
    assert bits.ue() == (5 if req.frame_is_p else 7)
    assert bits.ue() == 0
    assert bits.read(4) == req.frame_num
    if req.frame_is_p:
        assert bits.read(3) == 0
    else:
        assert bits.ue() == req.idr_pic_id
        assert bits.read(2) == 0
    assert bits.ue() == 2 * abs(delta) - int(delta > 0)
    assert bits.ue() == idc
    assert bits.ue() == bits.ue() == 0
    return bits


def _recovery(unit: bytes, count: int) -> None:
    assert unit[:2] == b"\x06\x06"
    assert unit[2] == len(unit) - 4
    assert unit[-1] == 0x80
    bits = _Bits(unit[3:-1])
    assert bits.ue() == count
    assert bits.read(4) == 0b1000
    bits.padding()


def test_regular_and_extra_boundaries() -> None:
    requests = picture_requests(6, slice_rows=3, refresh_rows=2)
    result = encode_pictures([_gray()] * 6, requests)
    prefix = _units(result.pictures[0])[:2]
    assert [unit[0] for unit in prefix] == [0x67, 0x68]
    for i, boundary in enumerate((None, 2, 4, 6, None, 2)):
        units = _units(result.pictures[i])
        if i in (0, 1, 5):
            assert units[:2] == prefix
            units = units[2:]
        if i in (1, 5):
            _recovery(units.pop(0), 3)
        rows = sorted({0, 3, 6, boundary or 0})
        for row, unit in zip(rows, units, strict=True):
            _header(unit, requests[i], row, 2 if row == boundary else 0)


@pytest.mark.parametrize(("height", "refresh"), [(3, 1023), (3, 2), (5, 2), (16, 1), (17, 1)])
def test_recovery_count_limit(height: int, refresh: int) -> None:
    result = encode_sequence([_gray(height)] * 2, refresh_rows=refresh, slice_rows=1023)
    units = _units(result.pictures[1])
    assert units[:2] == _units(result.pictures[0])[:2]
    count = (height - 1) // refresh
    if count <= 15:
        _recovery(units.pop(2), count)
    assert [u[0] for u in units[2:]] == [0x41] * (1 + int(refresh < height))
    if refresh >= height:
        for i, plane in enumerate(result.reconstruction[0]):
            np.testing.assert_array_equal(result.reconstruction[1][i], plane)


def test_changes_abort_and_restart_the_cycle() -> None:
    requests = picture_requests(8, idr_period=5)
    for i, refresh in enumerate((3, 1, 2, 0, 2, 3, 4, 3)):
        requests[i] = replace(requests[i], refresh_rows=refresh)
    result = encode_pictures([_gray()] * len(requests), requests)
    for i, boundary in enumerate((0, 1, 3, 0, 2, 0, 4, 0)):
        units = _units(result.pictures[i])
        if i in (0, 1, 4, 5, 6):
            assert [u[0] for u in units[:2]] == [0x67, 0x68]
            units = units[2:]
        if i in (1, 4, 6):
            _recovery(units.pop(0), 6 // requests[i].refresh_rows)
        _header(units.pop(0), requests[i], 0)
        if boundary:
            _header(units.pop(0), requests[i], boundary, 2)
        assert not units


def test_skip_run_ends_at_each_slice() -> None:
    requests = picture_requests(2, slice_rows=3)
    result = encode_pictures([_gray()] * 2, requests)
    for unit, row, count in zip(_units(result.pictures[1]), (0, 3, 6), (12, 12, 4), strict=True):
        bits = _header(unit, requests[1], row)
        assert bits.ue() == count
        bits.padding()


def test_slice_qp_follows_the_last_coded_delta() -> None:
    # The first two rows use QP 30. Buffer pressure adds four per row from row two.
    request = PictureRequest(False, rate=rate_settings(240), slice_rows=1)
    result = encode_pictures([_gray(5)], [request])
    for y, (unit, delta) in enumerate(zip(_units(result.stream)[2:], (0, 0, 0, 4, 8), strict=True)):
        _header(unit, request, y, delta=delta)


def test_refresh_rows_and_vector_limit() -> None:
    layout = PictureRows(7, 3, 2, 2)
    assert [i for i, row in enumerate(layout.rows) if row.refresh] == [2, 3]
    assert [i for i, row in enumerate(layout.rows) if row.limit_mv] == [1]
    assert [i for i, row in enumerate(layout.rows) if row.unfiltered_top] == [4]
    assert layout.next_start == 4


def test_refresh_keeps_the_search_result_and_uses_intra_costs() -> None:
    rng = np.random.default_rng(42)
    ref = tuple(rng.integers(0, 256, p.shape, np.uint8) for p in _gray(3))
    source = tuple(np.roll(p, -n, axis=1) for p, n in zip(ref, (2, 1, 1), strict=True))
    pos = Position(source, _gray(3), 0, 0, Row(slice_start=True, refresh=True))
    inter = InterDecision(ref, [[None] * 4 for _ in range(3)])
    decision = inter.decide(pos, 20)
    assert inter.searched == (8, 0)
    assert decision.mb.mv is None and not decision.skip
    expected = intra(pos, 20).mb
    assert decision.mb.intra == expected.intra
    assert decision.mb.luma.dc == expected.luma.dc
    assert decision.mb.luma.blocks == expected.luma.blocks


def test_intra_slice_is_independent_of_samples_and_contexts_above() -> None:
    rng = np.random.default_rng(9)
    frame = tuple(rng.integers(0, 256, p.shape, np.uint8) for p in _gray(4))
    changed = tuple(p.copy() for p in frame)
    for plane in changed:
        plane[: len(plane) // 2] = 128
    a = _units(encode_sequence([frame], slice_rows=2).stream)
    b = _units(encode_sequence([changed], slice_rows=2).stream)
    assert a[2] != b[2]
    assert a[3] == b[3]


def test_slice_excludes_all_top_vectors() -> None:
    grid = [[(12, 4)] * 3, [(3, 2), None, None]]
    pred = predictors(grid, 1, 1, (5, 6), slice_start=True)
    assert pred.coded == (3, 2)
    assert pred.search == (5, 6)
    assert pred.skip == ZERO


@pytest.mark.parametrize("vertical", [-16, -9, -8, -7, -4, -1, 0, 1, 16])
def test_search_at_the_band(vertical: int) -> None:
    plane = np.random.default_rng(42).integers(0, 256, (48, 64), np.uint8)
    ref = Reference(plane)
    target = (0, vertical)
    source = ref.block(16, 16, target)
    args = (ref, 16, 16, source, target, 1)
    assert search(*args) == (target, 0)
    mv, sad = search(*args, limit_mv=True)
    assert mv[1] <= -8 or mv[1] in (-4, 0)
    assert (sad == 0) == (vertical in (-16, -9, -8, -4, 0))


@pytest.mark.parametrize("name", ["slice_rows", "refresh_rows"])
@pytest.mark.parametrize("value", [-1, 1024, 1.5])
def test_row_input_range(name: str, value: float) -> None:
    with pytest.raises(ValueError, match=name):
        encode_pictures([_gray()], [PictureRequest(False, **{name: value})])
    with pytest.raises(ValueError, match=name):
        picture_requests(1, **{name: value})


def test_refresh_schedule_and_rate() -> None:
    requests = video_requests(18, 30, None, 240_000, 30, 100_000_000, 20, 44, 1, 2)
    rate = rate_settings(240_000, idr_period=0)
    expected = picture_requests(18, 30, 0, rate, 1, 2)
    paying = payback_settings(rate)
    assert (rate.p_target, paying.p_target) == (999, 968)
    assert requests == [expected[0], *(replace(r, rate=paying) for r in expected[1:])]
    assert all(r.frame_is_p for r in requests[1:])
    assert requests[-1].frame_num == 1
    assert not picture_requests(11)[10].frame_is_p


def _requests(count: int, period: int | None, bitrate: int | None, refresh: int) -> list[PictureRequest]:
    return video_requests(count, 30, period, bitrate, 30, 100_000_000, 20, 44, 3, refresh)


def test_payback_schedule() -> None:
    full = RateSettings(16666, 16666, 66664, 83330)
    paying = RateSettings(16666, 16146, 66664, 83330)
    requests = _requests(100, 0, 4_000_000, 3)
    assert [r.rate for r in requests] == [full] + [paying] * 96 + [full] * 3
    assert 0 <= (full.idr_target - full.mean) - 96 * (full.p_target - paying.p_target) < 96
    for count in (1, 2, 96, 97):
        assert _requests(count, None, 4_000_000, 3) == requests[:count]


@pytest.mark.parametrize(
    ("period", "bitrate", "refresh"), [(0, 4_000_000, 0), (16, 4_000_000, 3), (0, None, 3)]
)
def test_schedules_without_payback(period: int, bitrate: int | None, refresh: int) -> None:
    rate = rate_settings(bitrate, idr_period=period or 100) if bitrate else None
    assert _requests(100, period, bitrate, refresh) == picture_requests(100, 30, period, rate, 3, refresh)


def test_command_with_refresh(tmp_path: Path, capsys: pytest.CaptureFixture[str]) -> None:
    raw = tmp_path / "source.yuv"
    out = tmp_path / "out.264"
    raw.write_bytes(b"".join(p.tobytes() for p in _gray()) * 3)
    args = ["--size", "64x112", "--slice-rows", "3", "--refresh-rows", "2", "--bitrate", "240k"]
    assert main([*args, str(raw), str(out)]) == 0
    assert capsys.readouterr().out.splitlines()[:2] == [
        "set_mean 999, set_p_target 999, set_idr_target 3996, set_buf 4995, set_qp_min 20, set_qp_max 44",
        "set_p_target 968 in P pictures 1 to 2",
    ]
    expected = encode_sequence([_gray()] * 3, slice_rows=3, refresh_rows=2, bitrate=240_000)
    assert out.read_bytes() == expected.stream
    assert main([*args, "--frames", "1", str(raw), str(out)]) == 0
    assert capsys.readouterr().out.count("set_p_target") == 1
