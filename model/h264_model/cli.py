# Copyright 2026 Mark Gajevskis
# SPDX-License-Identifier: Apache-2.0

"""Command line encoder for planar 4:2:0 video."""

import argparse
import sys
from collections.abc import Iterator
from fractions import Fraction
from itertools import combinations
from pathlib import Path

from .intra_decision import Planes
from .sequence import encode_pictures
from .video import PAYBACK_PICTURES, RawVideo, video_requests


def _size(text: str) -> tuple[int, int]:
    try:
        width, height = (int(v) for v in text.lower().split("x"))
    except ValueError:
        raise argparse.ArgumentTypeError("size must be WIDTHxHEIGHT") from None
    return width, height


def _number(text: str) -> Fraction:
    unit = {"k": 1000, "M": 1_000_000}.get(text[-1:], 1)
    try:
        value = Fraction(text[:-1] if unit > 1 else text) * unit
    except (ValueError, ZeroDivisionError):
        value = Fraction(0)
    if value <= 0:
        raise argparse.ArgumentTypeError("expected a positive number")
    return value


def _progress(frames: RawVideo) -> Iterator[Planes]:
    for i, frame in enumerate(frames, 1):
        print(f"picture {i} of {len(frames)}", file=sys.stderr)
        yield frame


def _check_paths(source: Path, output: Path, recon: Path | None) -> None:
    paths = [source, output] if recon is None else [source, output, recon]
    for (a, file_a), (b, file_b) in combinations([(path, path.resolve()) for path in paths], 2):
        if file_a == file_b or (file_a.exists() and file_b.exists() and file_a.samefile(file_b)):
            raise ValueError(f"input, output and --recon must be different files ({a} and {b})")


def main(argv: list[str] | None = None) -> int:
    """Encode a raw file and optionally save the decoded reference pictures."""
    parser = argparse.ArgumentParser(prog="h264-model", description=__doc__)
    parser.add_argument("--size", type=_size, required=True, help="visible WIDTHxHEIGHT, e.g. 1920x1080")
    parser.add_argument("--frames", type=int, help="number of pictures (default all)")
    parser.add_argument(
        "--qp", type=int, default=30, help="constant or initial QP from 10 to 51 (default 30)"
    )
    parser.add_argument(
        "--chroma-qp-offset", type=int, default=0, help="Cb and Cr QP offset from -12 to 12 (default 0)"
    )
    parser.add_argument(
        "--idr-period",
        type=int,
        help="IDR spacing, 0 for one IDR (default 10, or 0 with refresh)",
    )
    parser.add_argument(
        "--slice-rows", type=int, default=0, help="macroblock rows per slice (0 for no regular splits)"
    )
    parser.add_argument(
        "--refresh-rows",
        type=int,
        default=0,
        help="intra macroblock rows per P picture (default 0)",
    )
    parser.add_argument("--drop", action="store_true", help="drop sparse unit levels in inter luma")
    parser.add_argument("--bitrate", type=_number, help="enable rate control in bit/s, e.g. 4M")
    parser.add_argument("--fps", type=_number, default=Fraction(30), help="pictures/s, e.g. 30000/1001")
    parser.add_argument(
        "--clk", type=_number, default=Fraction(100_000_000), help="clock in Hz (default 100M)"
    )
    parser.add_argument("--qp-min", type=int, default=20, help="rate control lower limit (default 20)")
    parser.add_argument("--qp-max", type=int, default=44, help="rate control upper limit (default 44)")
    parser.add_argument("--recon", type=Path, help="write the decoded pictures at the visible size")
    parser.add_argument("input", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args(argv)
    w, h = args.size
    try:
        _check_paths(args.input, args.output, args.recon)
        frames = RawVideo(args.input, w, h, args.frames)
        n = len(frames)
        requests = video_requests(
            n,
            args.qp,
            args.idr_period,
            args.bitrate,
            args.fps,
            args.clk,
            args.qp_min,
            args.qp_max,
            args.slice_rows,
            args.refresh_rows,
            args.drop,
            args.chroma_qp_offset,
        )
        result = encode_pictures(_progress(frames), requests)
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_bytes(result.stream)
        if args.recon is not None:
            args.recon.parent.mkdir(parents=True, exist_ok=True)
            with args.recon.open("wb") as stream:
                for luma, cb, cr in result.reconstruction:
                    for plane in (luma[:h], cb[: h // 2], cr[: h // 2]):
                        stream.write(plane.tobytes())
    except (OSError, ValueError) as error:
        print(f"h264-model: {error}", file=sys.stderr)
        return 1
    rate = requests[0].rate
    if rate:
        print(
            f"set_mean {rate.mean}, set_p_target {rate.p_target}, set_idr_target {rate.idr_target}, "
            f"set_buf {rate.buf}, set_qp_min {rate.qp_min}, set_qp_max {rate.qp_max}"
        )
        first_p = requests[1].rate if n > 1 else None
        if first_p and first_p.p_target != rate.p_target:
            count = min(n - 1, PAYBACK_PICTURES)
            print(f"set_p_target {first_p.p_target} in P pictures 1 to {count}")
    mode = f"{int(args.bitrate)} bit/s" if rate else f"constant QP {args.qp}"
    print(f"wrote {args.output} ({n} pictures {w}x{h}, {len(result.stream)} bytes; {mode})")
    return 0
