# Copyright 2026 Mark Gajevskis
# SPDX-License-Identifier: Apache-2.0

from random import Random

import cocotb
from bench import check, clock, drive, ready, run, tick

DEPTH = 116


def test_ring_ram() -> None:
    run(__file__, DEPTH=DEPTH)


@cocotb.test()
async def banks(dut: object) -> None:
    rng = Random(72)
    await clock(dut)
    memory = [0, *[rng.getrandbits(16) for _ in range(DEPTH - 2)], 65535]
    for addr, data in enumerate(memory):
        drive(dut, we=1, waddr=addr, wdata=data, re=0)
        await tick(dut)
    held = 0
    for i in range(12 * DEPTH):
        sweep = i < DEPTH or i >= 11 * DEPTH
        r = i % DEPTH if sweep else rng.randrange(DEPTH)
        w = r if i % 2 else rng.randrange(DEPTH)
        re = sweep or ready(rng)
        we = not sweep and ready(rng)
        data = rng.getrandbits(16)
        drive(dut, re=re, raddr=r, we=we, waddr=w, wdata=data)
        if re:
            held = memory[r]
        if we:
            memory[w] = data
        await tick(dut)
        check(dut, rdata=held)
