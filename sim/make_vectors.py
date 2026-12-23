#!/usr/bin/env python3
# Copyright 2026 Mark Gajevskis
# SPDX-License-Identifier: Apache-2.0

"""Writes the test vectors of tb_h264_enc_720p.sv with the reference model.

    make_vectors.py small      cqp_128x80 and rc_128x80, six pictures each
    make_vectors.py 720p       cqp_1280x720, two pictures (about half a minute)

    cqp_128x80      constant QP 30, IDR pictures 0 and 3
    rc_128x80       rate control, IDR pictures 0 and 3; two source pictures are
                    left out before picture 2, and the rate falls from 500 to
                    150 kbit/s there
    cqp_1280x720    constant QP 30, an IDR picture and a P picture

Needs Python 3.10 or later and NumPy. The pictures are synthetic and made with
integer arithmetic only, so the files are the same on every machine. The file
formats are described in tb_h264_enc_720p.sv.
"""

from __future__ import annotations

import argparse
from pathlib import Path
import sys

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "model"))

from h264_model import PictureRequest, encode_pictures, rate_settings  # noqa: E402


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
    up over it, a still colour ramp, and a patch that is new in every picture."""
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

    new = (x >= width - width // 5) & (y < height * 3 // 10)
    luma = np.where(new, 96 + noise(height, width, 100 + t) // 4, luma)

    def half(p: np.ndarray) -> np.ndarray:
        return (p[::2, ::2] + p[1::2, ::2] + p[::2, 1::2] + p[1::2, 1::2] + 2) >> 2

    return tuple(p.clip(0, 255).astype(np.uint8) for p in (luma, half(cb), half(cr)))


def encode(width: int, height: int, qp: int, controls: list, gaps: list, settings: list):
    """The source pictures and the model's result."""
    times = np.cumsum([gap + 1 for gap in gaps]) - 1
    frames = [picture(width, height, int(t)) for t in times]
    requests = [PictureRequest(is_p, number, idr, qp, rate, gap)
                for (is_p, number, idr), gap, rate in zip(controls, gaps, settings, strict=True)]
    return frames, encode_pictures(frames, requests)


def write_vector(path: Path, width: int, height: int, qp: int, controls: list, gaps: list,
                 settings: list) -> None:
    """Encodes the source pictures and writes the four files of one vector."""
    frames, result = encode(width, height, qp, controls, gaps, settings)
    lines = [f"{width} {height} {len(frames)} {qp}"]
    for (is_p, frame_num, idr_pic_id), gap, s, unit in zip(controls, gaps, settings,
                                                           result.pictures):
        cbr = [0] * 7 if s is None else [1, s.mean, s.p_target, s.idr_target,
                                         s.buf, s.qp_min, s.qp_max]
        lines.append(" ".join(str(int(v)) for v in
                              (is_p, frame_num, idr_pic_id, gap, *cbr, len(unit))))
    path.parent.mkdir(parents=True, exist_ok=True)
    path.with_suffix(".txt").write_text("\n".join(lines) + "\n")
    path.with_suffix(".264").write_bytes(result.stream)
    for suffix, pictures in ((".yuv", frames), (".rec.yuv", result.reconstruction)):
        path.with_suffix(suffix).write_bytes(b"".join(p.tobytes() for f in pictures for p in f))
    print(f"wrote {path}: {len(frames)} pictures {width}x{height}, {len(result.stream)} bytes")


def rate(bits: int):
    """Settings for a bit rate at 30 pictures/s, one IDR picture in three."""
    return rate_settings(bits, fps=30, idr_period=3)


# width, height, qp, controls, gaps, settings
SIX = [(i % 3 != 0, i % 3, i // 3) for i in range(6)]
CQP = (128, 80, 30, SIX, [0] * 6, [None] * 6)
RC = (128, 80, 34, SIX, [0, 0, 2, 0, 0, 0], [rate(500_000)] * 2 + [rate(150_000)] * 4)
CQP_720P = (1280, 720, 30, SIX[:2], [0] * 2, [None] * 2)


def small(out: Path) -> None:
    write_vector(out / "cqp_128x80", *CQP)
    write_vector(out / "rc_128x80", *RC)


def full(out: Path) -> None:
    write_vector(out / "cqp_1280x720", *CQP_720P)


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("which", choices=("small", "720p"))
    parser.add_argument("--out", type=Path, default=HERE / "vectors")
    args = parser.parse_args()
    (small if args.which == "small" else full)(args.out)
    return 0


if __name__ == "__main__":
    sys.exit(main())
