# Copyright 2026 Mark Gajevskis
# SPDX-License-Identifier: Apache-2.0

from random import Random

import cocotb
from bench import check, clock, drive, ready, registered_reset, run, tick


def test_subpel_rotator() -> None:
    run(__file__, TAG_W=12)


@cocotb.test()
async def spans(dut: object) -> None:
    rng = Random(235)
    await clock(dut)
    await registered_reset(dut)
    drive(dut, in_valid=1)
    await tick(dut)
    drive(dut, in_valid=0)
    await registered_reset(dut)
    pending = None
    for i in range(482):
        shift = i % 48
        data = rng.getrandbits(640) if i >= 96 else ((1 << 640) - 1 if i >= 48 else 0)
        tag = rng.getrandbits(12) if i >= 96 else (4095 if i >= 48 else 0)
        valid = i < 480 and (i < 96 or ready(rng))
        drive(dut, in_valid=valid, in_row=data, in_shift=shift, in_tag=tag)
        await tick(dut)
        check(dut, out_valid=pending is not None)
        if pending:
            check(dut, out_bytes=pending[0], out_tag=pending[1])
        pending = ((data >> (8 * (13 + shift))) & ((1 << 176) - 1), tag) if valid else None
    assert pending is None
