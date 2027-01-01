# Copyright 2026 Mark Gajevskis
# SPDX-License-Identifier: Apache-2.0

"""Examples of the public interface and the raw video command."""

import os
import subprocess
import sys
from collections.abc import Iterator
from fractions import Fraction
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
from h264_model.intra_decision import Planes
from h264_model.picture import encode_picture
from h264_model.video import RawVideo

ROOT = Path(__file__).resolve().parents[2]
FRAME_BYTES = 64 * 48 * 3 // 2
IDR = bytes.fromhex("000000016742c00bda11e40000000168ce047200000001658884f277df7d75d75d75d75e")
P = bytes.fromhex("00000001419a23c6c0")


def _gray(width: int = 64, height: int = 48) -> Planes:
    y = np.full((height, width), 128, dtype=np.uint8)
    return y, y[::2, ::2], y[::2, ::2]


def test_generator_of_gray_pictures() -> None:
    result = encode_sequence(_gray() for _ in range(2))
    assert result.pictures == [IDR, P]
    assert result.stream == IDR + P
    assert len(result.reconstruction) == 2
    for frame in result.reconstruction:
        for plane, expected in zip(frame, _gray(), strict=True):
            np.testing.assert_array_equal(plane, expected)
            assert plane.dtype == np.uint8


def test_generator_with_one_buffer() -> None:
    levels = (20, 200, 90)

    def pictures() -> Iterator[Planes]:
        planes = _gray()
        for level in levels:
            for plane in planes:
                plane[:] = level
            yield planes

    apart = [tuple(np.full_like(plane, level) for plane in _gray()) for level in levels]
    assert encode_sequence(pictures()).stream == encode_sequence(apart).stream


def test_generator_of_frames_with_more_than_planes() -> None:
    class Frame(tuple):
        """Three planes and the memory they came from."""

    def pictures() -> Iterator[Frame]:
        for _ in range(2):
            frame = Frame(_gray())
            frame.memory = memoryview(frame[0])
            yield frame

    assert encode_sequence(pictures()).pictures == [IDR, P]


@pytest.mark.parametrize("frame", [7, _gray()[:2], [[0] * 64] * 48, (1, 2, 3)])
def test_generator_of_something_else(frame: object) -> None:
    with pytest.raises(ValueError, match="planes"):
        encode_sequence(f for f in (frame,))


def test_frame_num_wraps_without_a_second_idr() -> None:
    requests = picture_requests(18, idr_period=0)
    assert requests[0] == PictureRequest(False)
    assert requests[16:] == [PictureRequest(True, 0), PictureRequest(True, 1)]
    assert picture_requests(4, idr_period=3)[3] == PictureRequest(False, idr_pic_id=1)
    assert len(encode_pictures([_gray()] * 18, requests).pictures) == 18


def test_idr_id_ignores_p_pictures() -> None:
    requests = [
        PictureRequest(False, idr_pic_id=3),
        PictureRequest(True, 1, 8, frame_gap=255),
        PictureRequest(False, idr_pic_id=8),
    ]
    assert len(encode_pictures([_gray()] * 3, requests).pictures) == 3


@pytest.mark.parametrize(("port", "limit"), [(0, 10), (9, 10), (52, 51), (63, 51)])
def test_six_bit_qp_is_clipped(port: int, limit: int) -> None:
    result = encode_pictures([_gray()], [PictureRequest(False, qp=port)])
    expected = {
        10: "000000016742c00bda11e40000000168ce010f2000000001658884f277df7d75d75d75d75e",
        51: "000000016742c00bda11e40000000168ce01972000000001658884f277df7d75d75d75d75e",
    }
    assert result.stream == bytes.fromhex(expected[limit])


@pytest.mark.parametrize(
    ("fps", "expected"),
    [
        (30, RateSettings(16666, 12820, 51280, 83330)),
        (29.97, RateSettings(16683, 12833, 51332, 83415)),
        (Fraction(30000, 1001), RateSettings(16683, 12833, 51332, 83415)),
    ],
)
def test_clock_cycles_round_prior_to_byte_division(
    fps: int | float | Fraction, expected: RateSettings
) -> None:
    assert rate_settings(4_000_000, fps) == expected


@pytest.mark.parametrize(
    ("requests", "message"),
    [
        ([PictureRequest(True)], "first picture must be IDR"),
        ([PictureRequest(False, qp=64)], "0 to 63"),
        ([PictureRequest(False, frame_gap=-1)], "frame_gap"),
        ([PictureRequest(False, frame_gap=256)], "255 stands for more"),
        ([PictureRequest(False, frame_num=1)], "IDR frame_num"),
        ([PictureRequest(False), PictureRequest(True, 2)], "P frame_num"),
        ([PictureRequest(False), PictureRequest(False)], "idr_pic_id"),
        ([PictureRequest(False), PictureRequest(True, 1, 7), PictureRequest(False)], "idr_pic_id"),
        ([PictureRequest(False), PictureRequest(True, qp=29)], "qp can change only"),
        ([PictureRequest(False), PictureRequest(True, rc_reset=True)], "rc_reset requires an IDR"),
        ([PictureRequest(False), PictureRequest(True, frame_num=16)], "frame_num"),
    ],
)
def test_port_errors(requests: list[PictureRequest], message: str) -> None:
    with pytest.raises(ValueError, match=message):
        encode_pictures([_gray()] * len(requests), requests)


@pytest.mark.parametrize(
    ("width", "height", "message"),
    [
        (80, 48, "even"),
        (32, 48, "width"),
        (64, 32, "height"),
        (64, 49, "even"),
        (2048, 48, "126"),
        (64, 544 * 16, "543"),
        (1024, 2064, "8192"),
    ],
)
def test_picture_limits(width: int, height: int, message: str, tmp_path: Path) -> None:
    with pytest.raises(ValueError, match=message):
        encode_sequence([_gray(width, height)])
    with pytest.raises(ValueError, match=message):
        RawVideo(tmp_path / "missing.yuv", width, height, None)


def test_geometry_and_plane_errors() -> None:
    y, u, v = _gray()
    with pytest.raises(ValueError, match="multiple of 32"):
        encode_sequence([_gray(20)])
    with pytest.raises(ValueError, match="4:2:0"):
        encode_sequence([(y, u, y)])
    with pytest.raises(ValueError, match="uint8"):
        encode_sequence([(y.astype(int), u, v)])
    with pytest.raises(ValueError, match="same size"):
        encode_sequence([_gray(), _gray(96)])
    with pytest.raises(ValueError, match="one PictureRequest"):
        encode_pictures([_gray()], [])
    with pytest.raises(ValueError, match="at least one"):
        encode_pictures([], [])


def test_picture_of_whole_macroblocks() -> None:
    with pytest.raises(ValueError, match="whole macroblocks, not 64x34"):
        encode_picture(_gray(height=34), None, 0, 0, 30, 30, None)
    luma, cb, _ = _gray(height=48)
    for wrong in (np.zeros((25, 32), np.uint8), np.zeros((24, 31), np.uint8)):
        with pytest.raises(ValueError, match="4:2:0"):
            encode_picture((luma, cb, wrong), None, 0, 0, 30, 30, None)


@pytest.mark.parametrize("height", [34, 40, 48])
def test_same_coded_height_is_not_enough(height: int) -> None:
    with pytest.raises(ValueError, match="same size"):
        encode_sequence([_gray(height=46), _gray(height=height)])


def test_narrow_rate_period() -> None:
    assert rate_settings(4_000_000, idr_period=np.int16(10)) == RateSettings(16666, 12820, 51280, 83330)


def test_payback_settings() -> None:
    rate = rate_settings(4_000_000, fps=30, idr_period=0, clock_hz=100_000_000)
    assert rate == RateSettings(16666, 16666, 66664, 83330)
    # The IDR target is 49,998 bytes above the mean: 520 for each of 96 P pictures and 78 left over.
    assert payback_settings(rate) == RateSettings(16666, 16146, 66664, 83330)
    custom = RateSettings(100, 80, 292, 600, 23, 41)
    assert payback_settings(custom) == RateSettings(100, 78, 292, 600, 23, 41)


@pytest.mark.parametrize(
    ("rate", "p_target"),
    [
        (RateSettings(500, 300, 100, 2500), 300),
        (RateSettings(np.uint16(500), 300, np.uint16(100), 2500), 300),
        (RateSettings(500, 0, 2000, 2500), 0),
        (RateSettings(500, 3, 2000, 2500), 0),
    ],
)
def test_payback_limits(rate: RateSettings, p_target: int) -> None:
    assert payback_settings(rate) == RateSettings(500, p_target, int(rate.idr_target), 2500)


def test_narrow_request_period() -> None:
    assert picture_requests(300, idr_period=np.uint8(10)) == picture_requests(300, idr_period=10)


def test_whole_rates_and_half_cycles() -> None:
    with pytest.raises(ValueError, match="bitrate"):
        rate_settings(Fraction(3, 2))
    with pytest.raises(ValueError, match="clock_hz"):
        rate_settings(1000, clock_hz=2.5)
    assert rate_settings(40, clock_hz=5, fps=2).mean == 2
    assert rate_settings(56, clock_hz=7, fps=2).mean == 4


def test_host_input_errors() -> None:
    with pytest.raises(ValueError, match="10 to 51"):
        encode_sequence([_gray()], qp=9)
    with pytest.raises(ValueError, match="idr_period"):
        encode_sequence([_gray()], idr_period=-1)
    with pytest.raises(ValueError, match="qp_min"):
        rate_settings(2000, qp_min=45, qp_max=40)
    with pytest.raises(ValueError, match="fps"):
        rate_settings(2000, fps=0)
    with pytest.raises(ValueError, match="bitrate"):
        rate_settings(-1)


def test_rate_too_large_for_buffer(tmp_path: Path, capsys: pytest.CaptureFixture[str]) -> None:
    with pytest.raises(ValueError, match=r"buf.*16777215"):
        rate_settings(900_000_000)
    raw = tmp_path / "gray.yuv"
    raw.write_bytes(bytes(FRAME_BYTES))
    output = tmp_path / "out.264"
    assert main(["--size", "64x48", "--bitrate", "900M", str(raw), str(output)]) == 1
    error = capsys.readouterr().err
    assert "buf" in error and "16777215" in error
    assert not output.exists()


def test_command_refuses_shared_files(tmp_path: Path, capsys: pytest.CaptureFixture[str]) -> None:
    raw = tmp_path / "gray.yuv"
    output = tmp_path / "out.264"
    recon = tmp_path / "decoded.yuv"
    raw.write_bytes(bytes([128]) * FRAME_BYTES)
    output.write_bytes(b"stream")
    recon.write_bytes(b"decoded")
    alias = tmp_path / "alias"
    alias.symlink_to(raw)
    link = tmp_path / "link"
    link.hardlink_to(output)
    new = tmp_path / "new"
    for stream, decoded in (
        (raw, recon),
        (output, alias),
        (output, link),
        (output, tmp_path / "dir/../link"),
        (new, tmp_path / "dir/../new"),
    ):
        assert main(["--size", "64x48", "--recon", str(decoded), str(raw), str(stream)]) == 1
        error = capsys.readouterr().err
        assert "different files" in error and "picture 1" not in error
        assert raw.read_bytes() == bytes([128]) * FRAME_BYTES
        assert output.read_bytes() == b"stream"
        assert recon.read_bytes() == b"decoded"
        assert not new.exists()


def test_module_command_writes_the_requested_prefix(tmp_path: Path) -> None:
    raw = tmp_path / "gray.yuv"
    raw.write_bytes(bytes([128]) * FRAME_BYTES * 3)
    output = tmp_path / "out.264"
    recon = tmp_path / "decoded.yuv"
    run = subprocess.run(
        [
            sys.executable,
            "-m",
            "h264_model",
            "--size",
            "64x48",
            "--frames",
            "2",
            "--recon",
            str(recon),
            str(raw),
            str(output),
        ],
        check=True,
        text=True,
        capture_output=True,
        env={**os.environ, "PYTHONPATH": str(ROOT / "model")},
    )
    assert output.read_bytes() == IDR + P
    assert recon.read_bytes() == bytes([128]) * FRAME_BYTES * 2
    assert run.stdout == f"wrote {output} (2 pictures 64x48, 45 bytes; constant QP 30)\n"
    assert run.stderr == "picture 1 of 2\npicture 2 of 2\n"


def test_rate_command_and_incomplete_picture(tmp_path: Path, capsys: pytest.CaptureFixture[str]) -> None:
    raw = tmp_path / "in.yuv"
    output = tmp_path / "out.264"
    raw.write_bytes(bytes([128]) * FRAME_BYTES * 2)
    args = [
        "--size",
        "64x48",
        "--bitrate",
        "4M",
        "--clk",
        "100e6",
        "--fps",
        "30",
        "--idr-period",
        "0",
        str(raw),
        str(output),
    ]
    assert main(args) == 0
    assert capsys.readouterr().out == (
        "set_mean 16666, set_p_target 6666, set_idr_target 26664, set_buf 83330, "
        "set_qp_min 20, set_qp_max 44\n"
        f"wrote {output} (2 pictures 64x48, 45 bytes; 4000000 bit/s)\n"
    )
    assert output.read_bytes() == IDR + P
    raw.write_bytes(bytes(FRAME_BYTES - 1))
    assert main(args) == 1
    assert "whole" in capsys.readouterr().err


@pytest.mark.skipif(not (ROOT / "sim/vectors").is_dir(), reason="simulation vectors are optional")
def test_simulation_vectors(tmp_path: Path) -> None:
    """Compare control words, source, bitstream and reconstruction for the small vectors."""
    subprocess.run(
        [sys.executable, str(ROOT / "sim/make_vectors.py"), "small", "--out", str(tmp_path)], check=True
    )
    for name in ("cqp_128x80", "rc_128x80", "refresh_128x80", "chroma_128x80", "crop_128x72"):
        for suffix in (".txt", ".yuv", ".264", ".rec.yuv"):
            expected = ROOT / "sim/vectors" / (name + suffix)
            assert (tmp_path / expected.name).read_bytes() == expected.read_bytes()
