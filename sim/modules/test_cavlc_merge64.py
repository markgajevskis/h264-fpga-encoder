# Copyright 2026 Mark Gajevskis
# SPDX-License-Identifier: Apache-2.0

from random import Random

import cocotb
from bench import check, drive, ready, reset, run, start, tick


def test_cavlc_merge64() -> None:
    run(__file__)


@cocotb.test()
async def drain(dut: object) -> None:
    rng = Random(23)
    await start(dut)
    drive(dut, in_valid=1, in_length=32, in_value=0, drain_stall=1, flush=0)
    for _ in range(5):
        await tick(dut)
    check(dut, in_ready=0)
    await reset(dut)
    check(dut, empty=1, wr_valid=0)
    for tail in range(8):
        widths = [32] * 6 + list(range(33)) + [rng.randrange(33) for _ in range(60)]
        widths.append((tail - sum(widths)) % 8)
        words = [(n, rng.getrandbits(n) if i else 0xFFFFFFFF) for i, n in enumerate(widths)]
        pending = ""
        for cycle in range(1500):
            stall = cycle >= 4 and not ready(rng)
            drive(dut, drain_stall=stall, in_valid=bool(words), flush=not words)
            if words:
                n, value = words[0]
                drive(dut, in_length=n, in_value=value)
                if dut.in_ready.value:
                    words.pop(0)
                    if n:
                        pending += f"{value:0{n}b}"
            await tick(dut)
            if cycle < 3:
                check(dut, wr_valid=cycle == 2)
            if stall:
                check(dut, wr_valid=0)
            if dut.wr_valid.value:
                chunk = pending[:8]
                assert len(chunk) == 8 or not words
                check(dut, wr_n=len(chunk), wr_data=int(chunk, 2))
                pending = pending[8:]
            if dut.empty.value:
                assert not pending
                if not words:
                    break
        else:
            raise AssertionError("queue did not drain")
        await tick(dut)
        check(dut, empty=1, wr_valid=0)
