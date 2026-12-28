# Copyright 2026 Mark Gajevskis
# SPDX-License-Identifier: Apache-2.0

from itertools import product
from random import Random

import cocotb
import numpy as np
from bench import check, drive, pack, ready, reset, run, start, tick
from h264_model.deblocking import _ALPHA, _BETA, _TC0, _filter


def test_deblock_edge_pipe() -> None:
    run(__file__)


@cocotb.test()
async def thresholds(dut: object) -> None:
    rng = Random(72)
    await start(dut)
    drive(dut, in_valid=1)
    for _ in range(4):
        await tick(dut)
    await reset(dut)
    pending = [None] * 4

    async def beat(expected: tuple | None = None) -> None:
        drive(dut, in_valid=expected is not None)
        pending.append(expected)
        await tick(dut)
        result = pending.pop(0)
        check(dut, out_valid=result is not None)
        if result:
            tag, p, q = result
            check(dut, out_tag=tag, p_out=p, q_out=q)

    for qp, chroma, bs in product(range(52), range(2), range(5)):
        a, b = _ALPHA[qp], _BETA[qp]
        tc = _TC0[qp][bs - 1] if 0 < bs < 4 else 0
        lines = [
            [0] * 4 + [a] * 4,
            [255] * 4 + [256 - a] * 4,
            [0, 0, b, 0, 6, 6, 6, 6],
            [255, 250, 255, 255, 249, 249, 249, 249],
            [rng.randrange(256) for _ in range(8)],
            [rng.randrange(120, 136) for _ in range(8)],
        ]
        for samples in lines:
            if not ready(rng):
                await beat()
            tag = rng.choice([0, 255, rng.randrange(256)])
            line = np.clip(samples, 0, 255)
            drive(
                dut,
                in_tag=tag,
                is_chroma=chroma,
                bS=bs,
                alpha=a,
                beta=b,
                tc0=tc,
                p=pack(line[:4], 8),
                q=pack(line[4:], 8),
            )
            if bs:
                _filter(line, bs, qp, bool(chroma))
            await beat((tag, pack(line[:4], 8), pack(line[4:], 8)))
    for _ in range(5):
        await beat()
    assert not any(pending)
