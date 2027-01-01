# Copyright 2026 Mark Gajevskis
# SPDX-License-Identifier: Apache-2.0

"""Chroma scaling, level limits, PPS lifetime and decoded picture sizes."""

import shutil
import subprocess
from dataclasses import replace
from pathlib import Path

import numpy as np
import pytest

from h264_model import (
    PictureRequest,
    RateSettings,
    SequenceResult,
    deblocking,
    encode_pictures,
    encode_sequence,
    picture_requests,
    rate_settings,
)
from h264_model.cli import main
from h264_model.intra_decision import Planes
from h264_model.macroblock import _component
from h264_model.parameter_sets import pps, sps
from h264_model.picture import encode_picture
from h264_model.quantisation import chroma_qp, limit_chroma_qp_offset
from h264_model.video import RawVideo


def test_mapping() -> None:
    # First index of each output from 30 through 39 in table 8-15.
    thresholds = (31, 32, 33, 35, 36, 38, 40, 42, 45, 48)
    for qp in range(52):
        for offset in range(-16, 16):
            index = max(0, min(qp + offset, 51))
            expected = min(index, 29) + sum(index >= t for t in thresholds)
            assert chroma_qp(qp, offset) == expected, (qp, offset)


def test_port_limits() -> None:
    for qp in range(10, 52):
        for port in range(-16, 16):
            expected = max(-12, min(12, port))
            if qp + expected < 4:
                expected = 4 - qp
            assert limit_chroma_qp_offset(qp, port) == expected


@pytest.mark.parametrize("intra", [True, False])
def test_chroma_levels(intra: bool) -> None:
    y, x = np.indices((16, 16), dtype=np.int32)
    patterns = [np.zeros_like(x), *[((x // n + y // n) % 2) * 255 for n in (1, 4, 8)]]
    for qp in range(10, 52):
        for offset in range(max(-12, 4 - qp), 13):
            qpc = chroma_qp(qp, offset)
            for pattern in patterns:
                for src in (pattern[:8, :8], 255 - pattern[:8, :8]):
                    component = _component(src, 255 - src, qpc, intra)
                    assert max(map(abs, component.dc)) <= 2063
                    assert np.abs(component.blocks).max() <= 2063
                    if qpc == 4 and np.all(src == 0):
                        assert component.dc[0] == -2040


def test_filter_maps_each_side(monkeypatch: pytest.MonkeyPatch) -> None:
    seen = []

    def record(line: np.ndarray, strength: int, qp: int, chroma: bool) -> None:
        if strength == 4 and chroma:
            seen.append(qp)

    monkeypatch.setattr(deblocking, "_filter", record)
    planes = tuple(np.zeros((2 * n, n), np.uint8) for n in (16, 8, 8))
    data = deblocking.FilterData([[28], [40]], [[None], [None]], [], 4)
    deblocking.deblock(planes, data)
    # Indices 32 and 44 map to 31 and 37. Mapping their mean would give 35.
    assert seen == [34] * 16


def _bytes(frames: list[Planes]) -> bytes:
    return b"".join(plane.tobytes() for frame in frames for plane in frame)


def _visible(frames: list[Planes], height: int) -> list[Planes]:
    return [(y[:height], cb[: height // 2], cr[: height // 2]) for y, cb, cr in frames]


def _decode(result: SequenceResult, height: int | None = None) -> None:
    if shutil.which("ffmpeg") is None:
        pytest.skip("needs ffmpeg")
    command = [
        "ffmpeg",
        "-v",
        "error",
        "-xerror",
        "-err_detect",
        "explode",
        "-threads",
        "1",
        "-f",
        "h264",
        "-i",
        "-",
        "-threads",
        "1",
        "-f",
        "rawvideo",
        "-pix_fmt",
        "yuv420p",
        "-",
    ]
    decoded = subprocess.run(command, input=result.stream, capture_output=True, check=True)
    assert not decoded.stderr
    frames = result.reconstruction
    assert decoded.stdout == _bytes(frames if height is None else _visible(frames, height))


@pytest.mark.parametrize("name", ["cqp_128x80", "rc_128x80", "refresh_128x80", "crop_128x72"])
def test_zero_offset_vectors(name: str) -> None:
    base = Path(__file__).resolve().parents[2] / "sim" / "vectors" / name
    header, *rows = base.with_suffix(".txt").read_text().splitlines()
    width, height, count, qp = map(int, header.split())
    requests = []
    for row in rows:
        is_p, number, idr, gap, rc, mean, p, i, buf, low, high, _, *options = map(int, row.split())
        rate = RateSettings(mean, p, i, buf, low, high) if rc else None
        slices, refresh, drop = [*options, 0, 0, 0][:3]
        requests.append(
            PictureRequest(
                bool(is_p),
                number,
                idr,
                qp,
                rate,
                gap,
                slice_rows=slices,
                refresh_rows=refresh,
                drop=bool(drop),
                chroma_qp_offset=0,
            )
        )
    result = encode_pictures(RawVideo(base.with_suffix(".yuv"), width, height, count), requests)
    assert result.stream == base.with_suffix(".264").read_bytes()
    assert _bytes(result.reconstruction) == base.with_suffix(".rec.yuv").read_bytes()
    _decode(result, height)


def _frames(count: int) -> list[Planes]:
    rng = np.random.default_rng(42)
    y = rng.integers(0, 256, (48, 64), np.uint8)
    return [(y, *(rng.integers(0, 256, (24, 32), np.uint8) for _ in range(2))) for _ in range(count)]


@pytest.mark.parametrize("crop", range(2, 16, 2))
def test_repeated_lines(crop: int) -> None:
    frames = _visible(_frames(2), 48 - crop)
    padded = [
        tuple(p[np.minimum(np.arange(h), len(p) - 1)] for p, h in zip(frame, (48, 24, 24), strict=True))
        for frame in frames
    ]
    full = encode_sequence(padded)
    result = encode_sequence(frames)
    assert full.stream.startswith(sps(4, 3))
    assert result.stream == sps(4, 3, crop) + full.stream[len(sps(4, 3)) :]
    for actual, expected in zip(result.reconstruction, full.reconstruction, strict=True):
        assert [p.shape for p in actual] == [(48, 64), (24, 32), (24, 32)]
        for plane, reference in zip(actual, expected, strict=True):
            np.testing.assert_array_equal(plane, reference)


@pytest.mark.parametrize("height", [34, 40, 46])
def test_decode_visible_lines(height: int) -> None:
    _decode(encode_sequence(_visible(_frames(2), height)), height)


def test_reference_without_the_last_lines() -> None:
    source = _frames(1)[0]
    _, reference = encode_picture(source, None, 0, 0, 30, 30, None, crop_bottom=8)
    with pytest.raises(ValueError, match="reference must have the size of the source"):
        encode_picture(source, _visible([reference], 40)[0], 1, 0, 30, 30, None)


@pytest.mark.parametrize("crop_bottom", [-2, 3, 16])
def test_crop_limits_of_p_pictures(crop_bottom: int) -> None:
    source = _frames(1)[0]
    _, reference = encode_picture(source, None, 0, 0, 30, 30, None)
    with pytest.raises(ValueError, match="crop_bottom must be even and 0 to 14"):
        encode_picture(source, reference, 1, 0, 30, 30, None, crop_bottom=crop_bottom)


def test_cli_visible_lines(tmp_path: Path) -> None:
    frames = _visible(_frames(2), 40)
    src, dst, recon = tmp_path / "input.yuv", tmp_path / "output.264", tmp_path / "recon.yuv"
    src.write_bytes(_bytes(frames))
    assert main(["--size", "64x40", "--recon", str(recon), str(src), str(dst)]) == 0
    result = encode_sequence(frames)
    assert dst.read_bytes() == result.stream
    assert recon.read_bytes() == _bytes(_visible(result.reconstruction, 40))


@pytest.mark.parametrize("rc", [False, True])
@pytest.mark.parametrize("refresh", [False, True])
def test_offset_lifetime(rc: bool, refresh: bool) -> None:
    offsets = [-16, 9, -1, 15, -12, 6, 2]
    frames = _frames(len(offsets))
    requests = picture_requests(
        len(frames),
        qp=30,
        idr_period=0 if refresh else 3,
        rate=rate_settings(180_000) if rc else None,
        slice_rows=2 if refresh else 0,
        refresh_rows=int(refresh),
        drop=refresh,
    )
    starts = {0: -12, 1: 9, 4: -12} if refresh else {0: -12, 3: 12, 6: 2}
    held = []
    for index, req in enumerate(requests):
        requests[index] = replace(req, chroma_qp_offset=offsets[index])
        if index in starts:
            active = starts[index]
        held.append(replace(req, chroma_qp_offset=active))
    result = encode_pictures(frames, requests)
    assert result.stream == encode_pictures(frames, held).stream
    for index, picture in enumerate(result.pictures):
        if index in starts:
            assert pps(30, starts[index]) in picture
        else:
            assert b"\x00\x00\x00\x01\x68" not in picture
    _decode(result)


def _offset_command(tmp_path: Path) -> tuple[list[Planes], list[str], Path]:
    frames = _frames(2)
    src, dst = tmp_path / "input.yuv", tmp_path / "output.264"
    src.write_bytes(_bytes(frames))
    args = ["--size", "64x48", "--qp", "10", str(src), str(dst), "--chroma-qp-offset"]
    return frames, args, dst


def test_cli_offset(tmp_path: Path) -> None:
    frames, args, dst = _offset_command(tmp_path)
    assert main([*args, "-12"]) == 0
    result = encode_sequence(frames, qp=10, chroma_qp_offset=-12)
    assert pps(10, -6) in result.stream
    assert result.stream == dst.read_bytes()
    _decode(result)


def test_cli_offset_out_of_range(tmp_path: Path, capsys: pytest.CaptureFixture[str]) -> None:
    frames, args, _ = _offset_command(tmp_path)
    for value in (-13, 13):
        assert main([*args, str(value)]) == 1
        assert "chroma_qp_offset" in capsys.readouterr().err
        with pytest.raises(ValueError, match="chroma_qp_offset"):
            encode_sequence(frames, chroma_qp_offset=value)


@pytest.mark.parametrize("offset", [-17, 16, 1.5])
def test_invalid_port(offset: float) -> None:
    with pytest.raises(ValueError, match="chroma_qp_offset"):
        encode_pictures(_frames(1), [PictureRequest(False, chroma_qp_offset=offset)])


@pytest.mark.parametrize("port", [0, 10, 11, 12, 13, 14, 15, 16, 63])
def test_extreme_pictures(port: int) -> None:
    luma = np.full((48, 64), 128, np.uint8)
    y, x = np.indices((24, 32))
    frames = []
    for size in (32, 4, 8):
        pattern = (((y // size + x // size) % 2) * 255).astype(np.uint8)
        frames.extend([(luma, pattern, 255 - pattern), (luma, 255 - pattern, pattern)])
    requests = picture_requests(len(frames), qp=port, idr_period=2, chroma_qp_offset=-16)
    result = encode_pictures(frames, requests)
    qp = min(51, max(10, port))
    assert pps(qp, max(-12, 4 - qp)) in result.pictures[0]
    _decode(result)
