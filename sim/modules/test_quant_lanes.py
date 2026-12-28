# Copyright 2026 Mark Gajevskis
# SPDX-License-Identifier: Apache-2.0

from random import Random

import cocotb
import numpy as np
from bench import check, drive, lanes, reset, run, signed, start, tick
from h264_model.quantisation import quantise, rescale, rescale_dc


def test_quant_lanes() -> None:
    run(__file__, "quant_tables_pkg")


def scale(values: list[int], classes: list[int], qp: int, op: str, intra: bool) -> list[int]:
    if op in ("luma", "chroma"):
        block = np.array(values).reshape(2, 2) if op == "chroma" else np.array(values)
        return rescale_dc(block, qp).ravel().tolist()
    samples = np.array(values, dtype=np.int64)[:, None, None] * np.ones((4, 4), dtype=np.int64)
    result = rescale(samples, qp) if op == "inverse" else quantise(samples, qp, intra, op == "dc")
    positions = [(0, 0), (0, 1), (1, 1)]
    return [int(result[i][positions[c]]) for i, c in enumerate(classes)]


@cocotb.test()
async def scaling(dut: object) -> None:
    rng = Random(21)
    await start(dut)
    drive(dut, qp_set=1, qp=51, beat_valid=1)
    for _ in range(3):
        await tick(dut)
    await reset(dut)
    check(dut, out_valid=0)
    pending = [None] * 3

    async def advance(result: list[int] | None = None) -> None:
        pending.append(result)
        await tick(dut)
        expected = pending.pop(0)
        check(dut, out_valid=expected is not None)
        if expected is not None:
            assert signed(dut.dout) == expected

    cases = [
        (op, qp)
        for qp in range(52)
        for op in ("ac", "dc", "inverse", "luma", "chroma")
        if op != "chroma" or qp <= 39
    ]
    rng.shuffle(cases)
    for op, qp in cases:
        inverse = op not in ("ac", "dc")
        selected = qp + 6 if op == "chroma" else qp
        for i in range(4):
            if rng.randrange(4) == 0:
                drive(dut, qp_set=0, beat_valid=0)
                await advance()
            classes = [rng.randrange(3) for _ in range(4)] if op in ("ac", "inverse") else [0] * 4
            limit = (4400 >> (qp // 6)) if inverse else 131071
            values = [rng.randint(-limit, limit) for _ in range(4)]
            if i < 2:
                values = [-limit - int(not inverse), 0, 1, limit]
            intra = bool(i % 2)
            drive(
                dut,
                beat_valid=1,
                qp_set=i == 0,
                qp=selected if not i else 0,
                op_iquant=inverse,
                dc_mode=op == "dc",
                intra_rounding=intra,
                dc_iq={"luma": 1, "chroma": 2}.get(op, 0),
            )
            lanes(dut.cls, classes)
            lanes(dut.din, values)
            await advance(scale(values, classes, qp, op, intra))
    drive(dut, beat_valid=0)
    for _ in range(4):
        await advance()
    assert not any(pending)
