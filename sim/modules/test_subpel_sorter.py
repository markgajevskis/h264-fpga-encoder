# Copyright 2026 Mark Gajevskis
# SPDX-License-Identifier: Apache-2.0

import cocotb
import numpy as np
from bench import check, clock, drive, pack, registered_reset, run, tick
from h264_model.interpolation import Reference
from h264_model.motion_search import _finalists


def test_subpel_sorter() -> None:
    run(__file__)


@cocotb.test()
async def finalists(dut: object) -> None:
    rng = np.random.default_rng(692)
    await clock(dut)
    await registered_reset(dut)
    for n in range(12):
        region = rng.integers(256, size=(24, 48))
        src = rng.integers(256, size=(16, 16))
        if n < 3:
            region.fill(0)
            src.fill(255 if n == 1 else 0)
        elif n < 6:
            y, x = [(0, 0), (4, 16), (8, 32)][n - 3]
            src = region[y : y + 16, x : x + 16]
        best = _finalists(Reference(region), 16, 4, src)[1:]
        drive(dut, clear=1, dec_valid=0)
        await tick(dut)
        check(dut, list_final=0)
        drive(dut, clear=0)
        spacing = 8 if n % 2 else 11
        # The last batch has nine entries. With no gaps all 296 records are consecutive.
        done = 298 if spacing == 8 else 35 * spacing + 11
        for cycle in range(done + 3):
            batch, gap = divmod(cycle, spacing)
            send = not gap and batch < 36
            drive(dut, dec_valid=send)
            if send:
                y, col = divmod(batch, 4)
                sums = [
                    np.abs(region[y : y + 16 : 2, x : x + 16 : 2] - src[::2, ::2]).sum()
                    for x in range(8 * col, 8 * col + 9)
                ]
                drive(dut, dec_batch=batch, dec_sads=pack(sums, 14))
            await tick(dut)
            if n == 0 and cycle == 123:
                await registered_reset(dut)
                check(dut, list_final=0)
                break
            check(dut, list_final=cycle + 1 >= done)
            if cycle + 1 >= done:
                check(
                    dut, fin_dx=pack([x // 4 for x, _ in best], 6), fin_dy=pack([y // 4 for _, y in best], 4)
                )
