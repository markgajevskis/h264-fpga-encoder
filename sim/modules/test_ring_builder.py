# Copyright 2026 Mark Gajevskis
# SPDX-License-Identifier: Apache-2.0

from itertools import product

import cocotb
import numpy as np
from bench import check, drive, load_words, pack, reset, run, start, tick, unsigned
from cocotb.triggers import Timer
from h264_model.intra_decision import RING_X, RING_Y
from h264_model.intra_prediction import Edges
from h264_model.scan import LUMA


def test_ring_builder() -> None:
    run(__file__)


@cocotb.test()
async def rings(dut: object) -> None:
    rng = np.random.default_rng(59)
    src, recon = rng.integers(256, size=(2, 16, 16))
    tops = rng.integers(256, size=(2, 20))
    lefts = rng.integers(256, size=(2, 16))
    src[0] = 0
    src[-1] = 255
    await start(dut)
    await load_words(dut, 0, src.ravel(), recon.ravel())
    await load_words(dut, 2, tops[0, :16])
    await load_words(dut, 3, tops[0, 16:])
    await load_words(dut, 4, lefts[0])
    drive(
        dut, tail_top=pack(tops[1, :16], 8), tail_top_right=pack(tops[1, 16:], 8), tail_left=pack(lefts[1], 8)
    )
    for addr, word in enumerate(src.reshape(-1, 4)):
        drive(dut, row_raddr=addr)
        await Timer(1, unit="ns")
        check(dut, row_rdata=pack(word, 8))
    for flags in product((False, True), repeat=4):
        above, right, beside, corner = flags
        px = 255 if corner else 0
        drive(dut, top_av=above, top_right_av=right, left_av=beside, corner_av=corner, corner_px=px)
        for preview, tail in product(range(2), repeat=2):
            top = tops[tail].copy()
            if not above:
                top[:16] = 0
            edges = Edges(top if right else top[:16], lefts[tail] * beside, px, above, beside)
            samples = edges.surround(src if preview else recon)[RING_Y, RING_X]
            for k, (y, x) in enumerate(LUMA):
                drive(dut, start=1, blk=k, preview_mode=preview, cross_from_tail=tail)
                await tick(dut)
                up = y > 0 or above
                left = x > 0 or beside
                extension = (right if x == 3 else above) if not y else RING_X[k, 9] != RING_X[k, 8]
                diagonal = up and left if k else corner
                assert unsigned(dut.avail_q) == [up, extension, left, diagonal]
                assert unsigned(dut.ring_q) == samples[k].tolist()
            drive(dut, blk=0)
            await reset(dut)
            assert unsigned(dut.ring_q) == samples[-1].tolist()
            drive(dut, start=0)
            await tick(dut)
            assert unsigned(dut.ring_q) == samples[-1].tolist()
