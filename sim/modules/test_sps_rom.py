# Copyright 2026 Mark Gajevskis
# SPDX-License-Identifier: Apache-2.0

from random import Random

import cocotb
import pytest
from bench import check, drive, reset, rom, run, start, tick
from h264_model.parameter_sets import sps

# Completion clock for each picture size in macroblocks and crop in luma lines.
SIZES = {
    (80, 45, 0): 21,
    (1, 1, 0): 19,
    (192, 192, 0): 22,
    (120, 68, 8): 22,
    **{(8, 5, crop): 20 if crop <= 4 else 21 for crop in range(2, 16, 2)},
}


@pytest.mark.parametrize(("width", "height", "crop"), SIZES)
def test_sps_rom(width: int, height: int, crop: int) -> None:
    run(__file__, W_MBS=width, H_MBS=height, CROP_BOTTOM=crop)


@cocotb.test()
async def sequence(dut: object) -> None:
    size = int(dut.W_MBS.value), int(dut.H_MBS.value), int(dut.CROP_BOTTOM.value)
    unit = sps(*size)
    if size == (120, 68, 8):
        assert unit == bytes.fromhex("00 00 00 01 67 42 c0 28 da 01 e0 08 9f 95")
    payload = unit[5:]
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
