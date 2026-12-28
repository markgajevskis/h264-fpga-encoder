# Copyright 2026 Mark Gajevskis
# SPDX-License-Identifier: Apache-2.0

from itertools import product
from random import Random

import cocotb
import numpy as np
from bench import check, clock, drive, pack, ready, registered_reset, run, tick
from h264_model.interpolation import chroma_block


def test_subpel_chroma() -> None:
    run(__file__)


@cocotb.test()
async def eighth_samples(dut: object) -> None:
    rng = Random(81)
    samples = np.random.default_rng(42)
    await clock(dut)
    await registered_reset(dut)
    drive(dut, in_valid=1, in_row=1)
    await tick(dut)
    drive(dut, in_valid=0)
    await registered_reset(dut)
    pending = None

    async def beat(result: tuple | None = None) -> None:
        nonlocal pending
        drive(dut, in_valid=result is not None)
        await tick(dut)
        if pending:
            plane, half, row, data = pending
            check(dut, chroma_we=1 << half, chroma_plane=plane, chroma_row=row - 1, chroma_data=data)
        else:
            check(dut, chroma_we=0)
        pending = result if result and result[2] else None

    for fx, fy in product(range(8), repeat=2):
        drive(dut, frac_x=fx, frac_y=fy)
        for plane in range(2):
            region = samples.integers(256, size=(9, 9))
            region[0] = 255 * plane
            block = chroma_block(region, 0, 0, (fx, fy))
            for half, row in product(range(2), range(9)):
                if fy and not ready(rng):
                    await beat()
                x = 4 * half
                drive(dut, in_plane=plane, in_half=half, in_row=row, in_bytes=pack(region[row, x : x + 5], 8))
                await beat((plane, half, row, pack(block[row - 1, x : x + 4], 8)))
    await beat()
    await beat()
