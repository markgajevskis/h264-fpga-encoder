#!/usr/bin/env python3
# Copyright 2026 Mark Gajevskis
# SPDX-License-Identifier: Apache-2.0

"""Writes the test vectors of tb_h264_enc_720p.sv with the reference model.

    make_vectors.py small      four 128x80 vectors and one 128x72 vector
    make_vectors.py 720p       cqp_1280x720, two pictures (about half a minute)
    make_vectors.py 1080p      cqp_1920x1080, two pictures

    cqp_128x80      constant QP 30, IDR pictures 0 and 3
    rc_128x80       rate control, IDR pictures 0 and 3; two source pictures are
                    left out before picture 2, and the rate falls from 500 to
                    150 kbit/s there
    refresh_128x80  rate control, two refresh cycles and sparse inter luma removal
    chroma_128x80   chroma QP offsets with saturated colours: on IDR pictures at QP 16,
                    at the start of a refresh cycle, at QP 10 where the encoder
                    limits the offset, and with a QP that changes between rows
    crop_128x72     rate control, three slices, one refresh cycle and sparse inter luma removal
    cqp_1280x720    constant QP 30, an IDR picture and a P picture
    cqp_1920x1080   the same with eight lines cropped and a slice in every macroblock row

Needs Python 3.10 or later and NumPy. The pictures are synthetic and made with
integer arithmetic only, so the files are the same on every machine. The file
formats are described in tb_h264_enc_720p.sv.
"""

from __future__ import annotations

import argparse
import sys
from dataclasses import replace
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "model"))

from h264_model import PictureRequest, RateSettings, encode_pictures, picture_requests, rate_settings  # noqa: E402
from h264_model.intra_decision import Planes  # noqa: E402


def noise(height: int, width: int, seed: int) -> np.ndarray:
    """0..255, a function of position and seed."""
    y, x = np.mgrid[0:height, 0:width].astype(np.uint32)
    v = x * np.uint32(0x9E3779B1) + y * np.uint32(0x85EBCA77) + np.uint32(seed * 7919)
    for shift, factor in ((15, 0x2C1B3C6D), (12, 0x297A2D39)):
        v = (v ^ (v >> np.uint32(shift))) * np.uint32(factor)
    return ((v ^ (v >> np.uint32(15))) & np.uint32(255)).astype(np.int64)


def texture(height: int, width: int, seed: int) -> np.ndarray:
    """Soft noise, repeating at its borders."""
    n = noise(height, width, seed)
    s = sum(np.roll(n, (dy, dx), (0, 1)) for dy in range(4) for dx in range(4)) // 16
    return (128 + 2 * (s - 128)).clip(0, 255)


def sample(tex: np.ndarray, y4: np.ndarray, x4: np.ndarray) -> np.ndarray:
    """``tex`` at quarter-sample positions, bilinear."""
    h, w = tex.shape
    y, x, fy, fx = (y4 >> 2) % h, (x4 >> 2) % w, y4 & 3, x4 & 3
    y1, x1 = (y + 1) % h, (x + 1) % w
    return ((4 - fy) * ((4 - fx) * tex[y, x] + fx * tex[y, x1])
            + fy * ((4 - fx) * tex[y1, x] + fx * tex[y1, x1]) + 8) >> 4


def picture(width: int, height: int, t: int) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Source picture ``t``: a texture that moves by 1.25 samples to the left and
    0.25 up per picture, a brighter square that moves by 3 to the right and 0.75
    up over it, a still colour ramp, and a patch that varies every picture."""
    y, x = np.mgrid[0:height, 0:width]
    back = sample(texture(64, 64, 1), 4 * y + t, 4 * x + 5 * t)
    luma = 60 + back // 2
    cb = 110 + back // 8
    cr = 150 - back // 8

    size = height * 2 // 5
    top4, left4 = 4 * (height // 2) - 3 * t, 4 * (width // 3) + 12 * t
    square = (4 * y >= top4) & (4 * y < top4 + 4 * size) & (4 * x >= left4) & (4 * x < left4 + 4 * size)
    front = sample(texture(48, 48, 2), 4 * y - top4, 4 * x - left4)
    luma = np.where(square, 90 + front // 2, luma)
    cb = np.where(square, 90 + front // 8, cb)

    ramp = (x < width // 3) & (y < height * 2 // 5)
    luma = np.where(ramp, 30 + (3 * x + 2 * y) * 48 // height, luma)
    cb = np.where(ramp, 70 + (2 * x + 3 * y) * 40 // height, cb)
    cr = np.where(ramp, 200 - (3 * x + y) * 40 // height, cr)

    patch = (x >= width - width // 5) & (y < height * 3 // 10)
    luma = np.where(patch, 96 + noise(height, width, 100 + t) // 4, luma)

    def half(p: np.ndarray) -> np.ndarray:
        return (p[::2, ::2] + p[1::2, ::2] + p[::2, 1::2] + p[1::2, 1::2] + 2) >> 2

    return tuple(p.clip(0, 255).astype(np.uint8) for p in (luma, half(cb), half(cr)))


def write_vector(path: Path, frames: list[Planes], requests: list[PictureRequest]) -> None:
    """Write the source, controls, stream and reconstruction for one vector."""
    if any(request.rc_reset for request in requests):
        raise ValueError("the vector format does not support rc_reset")
    height, width = frames[0][0].shape
    result = encode_pictures(frames, requests)
    lines = [f"{width} {height} {len(frames)} {requests[0].qp}"]
    for request, unit in zip(requests, result.pictures, strict=True):
        s = request.rate
        cbr = [0] * 7 if s is None else [1, s.mean, s.p_target, s.idr_target, s.buf, s.qp_min, s.qp_max]
        fields = [request.frame_is_p, request.frame_num, request.idr_pic_id, request.frame_gap]
        fields.extend((*cbr, len(unit)))
        override = request.qp != requests[0].qp
        if request.slice_rows or request.refresh_rows or request.drop or request.chroma_qp_offset or override:
            fields.extend((request.slice_rows, request.refresh_rows))
        if request.drop or request.chroma_qp_offset or override:
            fields.append(request.drop)
        if request.chroma_qp_offset or override:
            fields.append(request.chroma_qp_offset)
        if override:
            fields.append(request.qp)
        lines.append(" ".join(str(int(v)) for v in fields))
    path.parent.mkdir(parents=True, exist_ok=True)
    path.with_suffix(".txt").write_text("\n".join(lines) + "\n")
    path.with_suffix(".264").write_bytes(result.stream)
    for suffix, pictures in ((".yuv", frames), (".rec.yuv", result.reconstruction)):
        path.with_suffix(suffix).write_bytes(b"".join(p.tobytes() for f in pictures for p in f))


def generate(path: Path, width: int, height: int, requests: list[PictureRequest]) -> None:
    times = np.cumsum([r.frame_gap + 1 for r in requests]) - 1
    write_vector(path, [picture(width, height, int(t)) for t in times], requests)
    print(f"wrote {path.name} with {len(requests)} pictures")


def saturated(width: int, height: int, t: int) -> Planes:
    """Move saturated bars and a checkerboard over a patch of fine colour detail."""
    luma, cb, cr = picture(width, height, t)
    y, x = np.indices(cb.shape)
    cb[:] = 255 * (((x + 3 * t) // 8 + y // 16) % 2)
    cr[:] = 255 * (((x - t) // 3 + (y + t) // 5) % 2)
    cr[y >= height // 3] = noise(*cr.shape, 70 + t)[y >= height // 3]
    return luma, cb, cr


def colour_edge(width: int, height: int) -> Planes:
    """Grey with a luma step in the first macroblock row and a chroma step below that row."""
    luma = np.full((height, width), 128, np.uint8)
    luma[:16, 0] = 50
    cb = np.full((height // 2, width // 2), 128, np.uint8)
    cb[8:] = 159
    return luma, cb, 255 - cb


def small(out: Path) -> None:
    generate(out / "cqp_128x80", 128, 80, picture_requests(6, 30, 3))
    rc = picture_requests(6, 34, 3, rate_settings(150_000, idr_period=3))
    rc[:2] = picture_requests(2, 34, 3, rate_settings(500_000, idr_period=3))
    rc[2] = replace(rc[2], frame_gap=2)
    generate(out / "rc_128x80", 128, 80, rc)

    refresh = picture_requests(7, 32, 0, rate_settings(240_000, idr_period=0), refresh_rows=2)
    for i, rows in enumerate((2, 3, 1, 0, 2, 3, 1)):
        refresh[i] = replace(refresh[i], slice_rows=rows, drop=i in (1, 3, 4, 6))
    generate(out / "refresh_128x80", 128, 80, refresh)

    chroma = picture_requests(6, 16, 2)
    for i, offset in enumerate((-12, 15, 11, -16, -3, 5)):
        chroma[i] = replace(chroma[i], chroma_qp_offset=offset)
    chroma += [
        # The start of a refresh cycle sets the offset, its second picture does not.
        PictureRequest(False, idr_pic_id=3, qp=30, chroma_qp_offset=4),
        PictureRequest(True, frame_num=1, qp=30, refresh_rows=3, chroma_qp_offset=-7),
        PictureRequest(True, frame_num=2, qp=30, refresh_rows=3, chroma_qp_offset=15),
        # The lowest QP limits the offset to -6.
        PictureRequest(False, idr_pic_id=4, qp=10, chroma_qp_offset=-16),
        # Without a budget the QP rises from row to row, so the filter averages different chroma QPs.
        PictureRequest(False, idr_pic_id=5, qp=28, rate=RateSettings(1, 1, 1, 1), chroma_qp_offset=4),
    ]
    frames = [saturated(128, 80, i) for i in range(10)]
    write_vector(out / "chroma_128x80", [*frames, colour_edge(128, 80)], chroma)

    crop = picture_requests(5, 32, 4, rate_settings(240_000, idr_period=4),
                            slice_rows=2, refresh_rows=2, drop=True)
    generate(out / "crop_128x72", 128, 72, crop)


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("which", choices=("small", "720p", "1080p"))
    parser.add_argument("--out", type=Path, default=HERE / "vectors")
    args = parser.parse_args()
    if args.which == "small":
        small(args.out)
    else:
        width, height, slice_rows = (1280, 720, 0) if args.which == "720p" else (1920, 1080, 1)
        requests = picture_requests(2, slice_rows=slice_rows)
        generate(args.out / f"cqp_{width}x{height}", width, height, requests)
    return 0


if __name__ == "__main__":
    sys.exit(main())
