# Copyright 2026 Mark Gajevskis
# SPDX-License-Identifier: Apache-2.0

from itertools import product
from random import Random

import cocotb
import numpy as np
from bench import check, drive, lanes, ready, reset, run, start, tick, unsigned
from cocotb.triggers import Timer
from h264_model.intra_prediction import Edges
from h264_model.scan import CHROMA, LUMA


def test_intra_predictor() -> None:
    run(__file__, "block_mapping_pkg")


def predictions(dut: object, rng: Random, y: int, c: int, above: bool, beside: bool) -> list:
    rows = []
    for plane, name in enumerate(("y", "cb", "cr")):
        size = 8 if plane else 16
        top, left = ([rng.randrange(256) for _ in range(size)] for _ in range(2))
        top[0], left[-1] = 0, 255
        edges = Edges(np.array(top), np.array(left), 0, above, beside)
        lanes(getattr(dut, "top_" + name), top)
        lanes(getattr(dut, "left_" + name), left)
        data = edges.chroma(c) if plane else edges.luma(y)
        for i, j in CHROMA if plane else LUMA:
            for row in data[4 * i : 4 * i + 4, 4 * j : 4 * j + 4]:
                rows.append((plane, row.tolist()))
    return rows


@cocotb.test()
async def prediction_rows(dut: object) -> None:
    await start(dut)
    drive(dut, start=1, i16_mode=2, chroma_mode=0, pred_ready=0)
    await tick(dut)
    drive(dut, start=0)
    for _ in range(62):
        await tick(dut)
    check(dut, pred_valid=1)
    await reset(dut)
    check(dut, pred_valid=0, pred_beat_next=0)
    rng = Random(197)
    for above, beside in product((False, True), repeat=2):
        for y, c in product(range(3), repeat=2):
            if (not above and (y == 0 or c == 2)) or (not beside and (y == 1 or c == 1)):
                continue
            rows = predictions(dut, rng, y, c, above, beside)
            drive(dut, start=1, i16_mode=y, chroma_mode=c, top_av=above, left_av=beside)
            for cycle in range(1, 63):
                await tick(dut)
                drive(dut, start=0, i16_mode=0, chroma_mode=0, left_av=0, top_av=0)
                check(dut, pred_valid=cycle == 62)
            beat = 0
            for _ in range(500):
                take = ready(rng)
                drive(dut, pred_ready=take)
                await Timer(1, unit="ns")
                plane, pixels = rows[beat]
                check(dut, pred_valid=1, pred_plane=plane, pred_beat_next=(beat + take) % 96)
                assert unsigned(dut.pred_px) == pixels
                await tick(dut)
                beat += take
                if beat == 96:
                    break
            assert beat == len(rows)
            check(dut, pred_valid=0, pred_beat_next=0)
