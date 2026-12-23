# Copyright 2026 Mark Gajevskis
# SPDX-License-Identifier: Apache-2.0

"""One raster pass per slice followed by in-loop filtering (H.264 clauses 7.3.4 and 8)."""

import numpy as np

from .bitstream import nal
from .deblocking import FilterData, deblock
from .intra_decision import Planes, Position
from .macroblock_syntax import Slice
from .mode_decision import InterDecision, intra
from .motion_vectors import Vector
from .parameter_sets import pps, sps
from .rate_control import RateController
from .slice_header import slice_header


def encode_picture(
    source: Planes,
    reference: Planes | None,
    frame_num: int,
    idr_pic_id: int,
    base_qp: int,
    slice_qp: int,
    controller: RateController | None,
) -> tuple[bytes, Planes]:
    """Encode an IDR when reference is absent, otherwise a P picture."""
    h, w = source[0].shape
    width, height = w // 16, h // 16
    decoded = tuple(np.zeros_like(p) for p in source)
    is_p = reference is not None
    prefix = b"" if is_p else sps(width, height) + pps(base_qp)
    header = slice_header(is_p, frame_num, idr_pic_id, slice_qp - base_qp)
    syntax = Slice(header, is_p, slice_qp, width, height)
    vectors: list[list[Vector | None]] = [[None] * width for _ in range(height)]
    qp_map = [[0] * width for _ in range(height)]
    inter = InterDecision(reference, vectors) if reference is not None else None
    for y in range(height):
        qp = controller.row_qp(y) if controller else slice_qp
        for x in range(width):
            pos = Position(source, decoded, x, y)
            decision = inter.decide(pos, qp) if inter else intra(pos, qp)
            bits = syntax.write(decision, x, y, qp)
            if controller:
                controller.report_macroblock(y * width + x, bits)
            mb = decision.mb
            vectors[y][x] = mb.mv
            qp_map[y][x] = syntax.qp
            for i, component in enumerate((mb.luma, mb.cb, mb.cr)):
                decoded[i][pos.region(i)] = component.decoded
    payload = syntax.finish()
    unit = nal(1, 2, payload) if is_p else nal(5, 3, payload)
    deblock(decoded, FilterData(qp_map, vectors, syntax.counts[0]))
    return prefix + unit, decoded
