# Copyright 2026 Mark Gajevskis
# SPDX-License-Identifier: Apache-2.0

from random import Random

import cocotb
import pytest
from bench import check, drive, reset, rom, run, start, tick
from h264_model.parameter_sets import sps

# Completion clock for each picture size in macroblocks.
SIZES = {(80, 45): 21, (1, 1): 19, (192, 192): 22}


@pytest.mark.parametrize(("width", "height"), SIZES)
def test_sps_rom(width: int, height: int) -> None:
    run(__file__, W_MBS=width, H_MBS=height)


@cocotb.test()
async def sequence(dut: object) -> None:
    size = int(dut.W_MBS.value), int(dut.H_MBS.value)
    payload = sps(*size)[5:]
    rng = Random(53)
    await start(dut)
    for _ in range(5):
        drive(dut, start=1)
        await tick(dut)
        drive(dut, start=0)
        for _ in range(rng.randrange(len(payload))):
            await tick(dut)
        await reset(dut)
        check(dut, done=0, wr_valid=0)
        await rom(dut, payload, SIZES[size])
        await rom(dut, payload, SIZES[size])
        await tick(dut)
        check(dut, done=0, wr_valid=0)
