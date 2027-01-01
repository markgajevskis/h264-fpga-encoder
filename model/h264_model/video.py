# Copyright 2026 Mark Gajevskis
# SPDX-License-Identifier: Apache-2.0

"""Host interface for regular video sequences and planar 8-bit 4:2:0 files.

Use encode_sequence for a periodic IDR schedule. For changes to the rate or
gaps in the source, edit the list from picture_requests and call encode_pictures.
"""

from collections.abc import Iterable, Iterator, Sized
from dataclasses import replace
from fractions import Fraction
from numbers import Integral
from pathlib import Path

import numpy as np

from .intra_decision import Planes
from .rate_control import RateSettings
from .rows import check_rows
from .sequence import PictureRequest, SequenceResult, check_size, encode_pictures

Frequency = int | float | Fraction
PAYBACK_PICTURES = 96


def _period(idr_period: int) -> int:
    if not isinstance(idr_period, Integral) or idr_period < 0:
        raise ValueError("idr_period must be a nonnegative integer (0 for the first picture only)")
    return int(idr_period)


def _limits(qp_min: int, qp_max: int) -> None:
    if not all(isinstance(q, Integral) for q in (qp_min, qp_max)) or not 0 <= qp_min <= qp_max <= 51:
        raise ValueError("qp_min and qp_max must be integers from 0 to 51 with qp_min <= qp_max")


def _positive(value: Frequency, name: str) -> Fraction:
    try:
        number = Fraction(str(value))
    except (ValueError, ZeroDivisionError):
        raise ValueError(f"{name} must be a positive number") from None
    if number <= 0:
        raise ValueError(f"{name} must be a positive number")
    return number


def rate_settings(
    bitrate: int,
    fps: Frequency = 30,
    idr_period: int = 10,
    clock_hz: Frequency = 100_000_000,
    qp_min: int = 20,
    qp_max: int = 44,
) -> RateSettings:
    """Convert bit/s to bytes per picture after rounding to whole clock cycles.

    Bitrate and clock frequency must be whole numbers. Half a clock cycle
    rounds to the even number of cycles. The host assigns four P budgets to
    each IDR and five mean intervals to the buffer. Set idr_period to zero
    for an unending sequence with a steady P target equal to the mean.
    Without refresh, encode_sequence and the command line use the clip
    length for the rate budget when the IDR period is zero.
    """
    idr_period = _period(idr_period)
    _limits(qp_min, qp_max)
    qp_min, qp_max = int(qp_min), int(qp_max)
    clock = _positive(clock_hz, "clock_hz")
    if clock.denominator != 1:
        raise ValueError("clock_hz must be a whole number of Hz")
    bits = _positive(bitrate, "bitrate")
    if bits.denominator != 1:
        raise ValueError("bitrate must be a whole number of bit/s")
    cycles = round(clock / _positive(fps, "fps"))
    if not cycles:
        raise ValueError("rounded cycles per picture must be at least one")
    mean = int(bits) * cycles // (8 * int(clock))
    p = mean * idr_period // (idr_period + 3) if idr_period else mean
    return RateSettings(mean, p, 4 * p, 5 * mean, qp_min, qp_max)


def payback_settings(rate: RateSettings) -> RateSettings:
    """Lower the P target to spread the extra IDR bytes over 96 P pictures."""
    excess = max(0, int(rate.idr_target) - int(rate.mean))
    return replace(rate, p_target=max(0, int(rate.p_target) - excess // PAYBACK_PICTURES))


def _schedule(idr_period: int | None, refresh_rows: int) -> int:
    if idr_period is None:
        return 0 if refresh_rows else 10
    return _period(idr_period)


def picture_requests(
    count: int,
    qp: int = 30,
    idr_period: int | None = None,
    rate: RateSettings | None = None,
    slice_rows: int = 0,
    refresh_rows: int = 0,
    drop: bool = False,
    chroma_qp_offset: int = 0,
) -> list[PictureRequest]:
    """Schedule an IDR every ten pictures by default, or just once with refresh."""
    check_rows(slice_rows, refresh_rows)
    idr_period = _schedule(idr_period, refresh_rows)
    if not isinstance(count, Integral) or count < 1:
        raise ValueError("count must be a positive integer")
    count = int(count)
    if not isinstance(qp, Integral) or not 0 <= qp <= 63:
        raise ValueError("qp must be an integer from 0 to 63")
    if not isinstance(chroma_qp_offset, Integral) or not -16 <= chroma_qp_offset <= 15:
        raise ValueError("chroma_qp_offset must be an integer from -16 to 15")
    qp = int(qp)
    if rate is not None and not isinstance(rate, RateSettings):
        raise ValueError("rate must be RateSettings or None")
    period = idr_period or count
    return [
        PictureRequest(
            i % period != 0,
            i % period % 16,
            i // period % 16,
            qp,
            rate,
            slice_rows=int(slice_rows),
            refresh_rows=int(refresh_rows),
            drop=drop,
            chroma_qp_offset=int(chroma_qp_offset),
        )
        for i in range(count)
    ]


def _copy_planes(frame: Planes) -> Planes:
    """Copy the arrays of a frame. What is not a frame stays as it is, and encode_pictures refuses it."""
    if not isinstance(frame, (tuple, list)):
        return frame
    return tuple(np.array(plane) if isinstance(plane, np.ndarray) else plane for plane in frame)


def encode_sequence(
    frames: Iterable[Planes],
    qp: int = 30,
    idr_period: int | None = None,
    bitrate: int | None = None,
    fps: Frequency = 30,
    clock_hz: Frequency = 100_000_000,
    qp_min: int = 20,
    qp_max: int = 44,
    slice_rows: int = 0,
    refresh_rows: int = 0,
    drop: bool = False,
    chroma_qp_offset: int = 0,
) -> SequenceResult:
    """Encode Y, Cb, Cr frames at constant QP or a target bitrate in bit/s.

    Each plane is a 2-D uint8 array. The luma width is a multiple of 32 and the luma height even.
    The number of pictures must be known first, so the pictures of an iterator are copied. For a long
    stream call encode_pictures with a request for each picture.
    Both row counts are in macroblock rows. Zero disables each feature.
    The Cb and Cr offset ranges from -12 to 12 and keeps chroma QP at least 4.
    Set drop to remove sparse unit levels from inter luma.
    The default IDR period is ten, or zero with refresh. Zero schedules
    one IDR and budgets for a continuous stream with refresh or for the
    clip length without it. With a continuous budget, the first 96 P
    pictures pay back the extra bytes of the IDR picture.
    """
    if not isinstance(frames, Iterable):
        raise ValueError("frames must be an iterable of Y, Cb, Cr pictures")
    if not isinstance(frames, Sized):
        # The number of pictures must be known first, and a generator can fill the same arrays again.
        frames = [_copy_planes(frame) for frame in frames]
    requests = video_requests(
        len(frames),
        qp,
        idr_period,
        bitrate,
        fps,
        clock_hz,
        qp_min,
        qp_max,
        slice_rows,
        refresh_rows,
        drop,
        chroma_qp_offset,
    )
    return encode_pictures(frames, requests)


def video_requests(
    count: int,
    qp: int,
    idr_period: int | None,
    bitrate: int | None,
    fps: Frequency,
    clock_hz: Frequency,
    qp_min: int,
    qp_max: int,
    slice_rows: int = 0,
    refresh_rows: int = 0,
    drop: bool = False,
    chroma_qp_offset: int = 0,
) -> list[PictureRequest]:
    """Apply the same video settings to the command line and Python inputs."""
    if not isinstance(qp, Integral) or not 10 <= qp <= 51:
        raise ValueError("qp must be an integer from 10 to 51")
    if not isinstance(chroma_qp_offset, Integral) or not -12 <= chroma_qp_offset <= 12:
        raise ValueError("chroma_qp_offset must be an integer from -12 to 12")
    check_rows(slice_rows, refresh_rows)
    idr_period = _schedule(idr_period, refresh_rows)
    _limits(qp_min, qp_max)
    period = idr_period if refresh_rows else idr_period or count
    rate = None
    if bitrate is not None:
        rate = rate_settings(bitrate, fps, period, clock_hz, qp_min, qp_max)
    requests = picture_requests(count, qp, idr_period, rate, slice_rows, refresh_rows, drop, chroma_qp_offset)
    if rate is not None and period == 0:
        reduced = payback_settings(rate)
        for i in range(1, min(len(requests), PAYBACK_PICTURES + 1)):
            requests[i] = replace(requests[i], rate=reduced)
    return requests


class RawVideo:
    """Read a whole file or a specified prefix, one picture at a time."""

    def __init__(self, path: Path, width: int, height: int, frames: int | None) -> None:
        check_size(width, height)
        width, height = int(width), int(height)
        self.path, self.width, self.height = path, width, height
        self.frame_size = width * height * 3 // 2
        size = path.stat().st_size
        self.count = size // self.frame_size if frames is None else frames
        if frames is None and size % self.frame_size:
            raise ValueError(f"{path} must contain whole {width}x{height} 4:2:0 pictures")
        if self.count < 1 or self.count * self.frame_size > size:
            raise ValueError(
                f"{path} needs {max(1, self.count)} complete pictures of {self.frame_size} bytes"
            )

    def __len__(self) -> int:
        return self.count

    def __iter__(self) -> Iterator[Planes]:
        h, w = self.height, self.width
        n = h * w
        with self.path.open("rb") as stream:
            for _ in range(self.count):
                data = np.frombuffer(stream.read(self.frame_size), dtype=np.uint8)
                yield (
                    data[:n].reshape(h, w),
                    data[n : n + n // 4].reshape(h // 2, w // 2),
                    data[n + n // 4 :].reshape(h // 2, w // 2),
                )
