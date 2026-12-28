# Copyright 2026 Mark Gajevskis
# SPDX-License-Identifier: Apache-2.0

from random import Random

import cocotb
from bench import check, drive, reset, run, start, tick


def test_bit_chunker() -> None:
    run(__file__)


@cocotb.test()
async def chunks(dut: object) -> None:
    rng = Random(21)
    await start(dut)
    for interrupt in (True, False):
        drive(dut, start=1, n=28, code=0)
        await tick(dut)
        drive(dut, start=0)
        await tick(dut)
        check(dut, wr_valid=1, done=0)
        if interrupt:
            await reset(dut)
            check(dut, wr_valid=0, done=0)

    for n in range(29):
        for code in (0, (1 << 28) - 1, rng.getrandbits(28), rng.getrandbits(28)):
            drive(dut, start=1, n=n, code=code)
            await tick(dut)
            check(dut, wr_valid=0, done=int(n == 0))
            drive(dut, start=0, n=0, code=0)
            bits = f"{code:028b}"[28 - n :]
            for pos in range(0, n, 8):
                chunk = bits[pos : pos + 8]
                await tick(dut)
                check(dut, wr_valid=1, wr_n=len(chunk), wr_data=int(chunk, 2), done=int(pos + 8 >= n))
            await tick(dut)
            check(dut, wr_valid=0, done=0)
