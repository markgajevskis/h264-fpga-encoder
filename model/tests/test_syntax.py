# Copyright 2026 Mark Gajevskis
# SPDX-License-Identifier: Apache-2.0

"""Bit patterns from H.264 clauses 7 and 9 and fixed encoder examples."""

import pytest

from h264_model.bitstream import BitWriter, nal
from h264_model.cavlc import write_block
from h264_model.parameter_sets import pps, sps
from h264_model.slice_header import slice_header


def _bits(bw: BitWriter) -> str:
    length = bw.length
    return "".join(f"{byte:08b}" for byte in bw.finish())[:length]


def test_exp_golomb() -> None:
    bw = BitWriter()
    for n in range(5):
        bw.ue(n)
    assert _bits(bw) == "1" + "010" + "011" + "00100" + "00101"
    bw = BitWriter()
    for n in (0, 1, -1, 2, -2):
        bw.se(n)
    assert _bits(bw) == "10100110010000101"


def test_alignment_adds_a_byte_to_a_complete_word() -> None:
    bw = BitWriter()
    bw.write_bits(8, 0x9A)
    assert bw.finish() == bytes.fromhex("9a80")


@pytest.mark.parametrize("value", range(5))
def test_emulation_prevention(value: int) -> None:
    payload = bytes([0, 0, value])
    escaped = bytes([0, 0, 3, value]) if value <= 3 else payload
    assert nal(5, 3, payload) == bytes.fromhex("0000000165") + escaped


def test_repeated_zero_pairs_restart_the_escape_count() -> None:
    assert nal(1, 2, bytes(5)) == bytes.fromhex("0000000141 000003 00000300")


@pytest.mark.parametrize(
    ("levels", "nc", "code"),
    [
        ([0] * 16, 0, "1"),
        ([0] * 15, 2, "11"),
        ([0] * 16, 4, "1111"),
        ([0] * 16, 8, "000011"),
        ([0] * 4, -1, "01"),
        ([1, -1, 1, -1], -1, "00000001011"),
        ([2] + [0] * 14, 2, "00101111"),
        ([1] * 16, 4, "00000000100001101010101010101010101010"),
        ([2] * 16, 0, "000000000000010010010010010010010010010010010010010010010010010"),
        ([1] + [0] * 14 + [-1], 0, "0011000000000000000001"),
        ([2064] + [0] * 15, 0, "00010100000000000000011111111111101"),
        ([-2064] + [0] * 15, 0, "00010100000000000000011111111111111"),
    ],
)
def test_cavlc_tokens_runs_and_twelve_bit_escape(levels: list[int], nc: int, code: str) -> None:
    bw = BitWriter()
    write_block(bw, levels, nc)
    assert _bits(bw) == code


def test_parameter_sets_for_one_macroblock() -> None:
    assert sps(1, 1) == bytes.fromhex("000000016742c00bda79")
    assert pps(30) == bytes.fromhex("0000000168ce0472")


def test_sps_1080p() -> None:
    assert sps(120, 68, 8) == bytes.fromhex("00 00 00 01 67 42 c0 28 da 01 e0 08 9f 95")


@pytest.mark.parametrize(
    ("crop", "tail"),
    [(0, "e4"), (2, "fe90"), (4, "fed0"), (6, "fe44"), (8, "fe54"), (10, "fe64"), (12, "fe74"), (14, "fe21")],
)
def test_sps_bottom_offset(crop: int, tail: str) -> None:
    assert sps(4, 3, crop) == bytes.fromhex("000000016742c00bda11" + tail)


@pytest.mark.parametrize("crop", [-2, 3, 16])
def test_invalid_bottom_offset(crop: int) -> None:
    with pytest.raises(ValueError, match="even and 0 to 14"):
        sps(4, 3, crop)


@pytest.mark.parametrize(
    ("width", "height", "level"), [(126, 3, 31), (4, 34, 11), (80, 45, 31), (8, 5, 11), (4, 543, 51)]
)
def test_level_for_picture_dimensions(width: int, height: int, level: int) -> None:
    assert sps(width, height)[7] == level


@pytest.mark.parametrize("length", [0, 3, 5, 14, 17])
def test_invalid_block_length(length: int) -> None:
    bw = BitWriter()
    with pytest.raises(ValueError, match="4, 15 or 16"):
        write_block(bw, [0] * length, 0)
    assert bw.length == 0


def test_negative_slice_qp_delta() -> None:
    assert _bits(slice_header(False, 0, 0, -2)) == "100010001000010000101111"
    assert _bits(slice_header(True, 1, 0, -2)) == "1001101000100000101111"
