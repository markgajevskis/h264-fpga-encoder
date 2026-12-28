# Copyright 2026 Mark Gajevskis
# SPDX-License-Identifier: Apache-2.0

from itertools import product

import cocotb
import numpy as np
from bench import check, clock, drive, pack, registered_reset, run, tick
from h264_model.interpolation import Reference


def test_subpel_planes() -> None:
    run(__file__, "subpel_filters")


def neighbours(ref: Reference, x: int, y: int, step: int) -> np.ndarray:
    return np.stack(
        [ref.block(3, 3, (x + i, y + j)) for j, i in product((-step, 0, step), repeat=2) if i or j]
    )


def compare(dut: object, blocks: np.ndarray, k: int, quarter: bool, reverse: bool = False) -> None:
    row, col = divmod(k, 4)
    if reverse:
        col = 3 - col
    check(dut, ref_stage=quarter, ref_ord=k, ref_col=col)
    data = blocks[:, row, 4 * col : 4 * col + 4].ravel()
    if quarter:
        check(dut, quarter_avg=pack(255 - data, 8))
    else:
        check(dut, half_rows=pack(data, 8))


@cocotb.test()
async def refinement(dut: object) -> None:
    await clock(dut)
    await registered_reset(dut)
    rng = np.random.default_rng(774)
    for n in range(3):
        data = rng.integers(256, size=(22, 22))
        data[0, 0], data[-1, -1] = 0, 255
        ref = Reference(data)
        half = neighbours(ref, 0, 0, 2)
        for t in range(96):
            row, p = divmod(t, 4)
            drive(dut, rg_valid=t < 88, rg_row=row, rg_phase=p)
            if t < 88:
                drive(dut, rg_bytes=pack(data[row, 4 * p : 4 * p + 10], 8))
            await tick(dut)
            k = t + 1 - 31
            check(dut, ref_valid=0 <= k < 64, luma_we=0)
            if 0 <= k < 64:
                compare(dut, half, k, False)
        for final in (False, True):
            offsets = range(-3, 4) if final else (-2, 0, 2)
            for x, y in product(offsets, repeat=2):
                block = ref.block(3, 3, (x, y)) if final else neighbours(ref, x, y, 1)
                drive(dut, pass_start=1, pass_final=final, pass_x=x, pass_y=y)
                delay = 2 if final else 6
                for t in range(1, delay + 65):
                    await tick(dut)
                    drive(dut, pass_start=0, pass_x=0, pass_y=0)
                    k = t - delay
                    valid = 0 <= k < 64
                    row, col = divmod(k, 4)
                    if x > 0:
                        col = 3 - col
                    check(dut, ref_valid=valid and not final, luma_we=(1 << col) if valid and final else 0)
                    if valid and final:
                        check(dut, luma_row=row, luma_data=pack(block[row, 4 * col : 4 * col + 4], 8))
                    elif valid:
                        compare(dut, block, k, True, x > 0)
                    if not n and t == 24:
                        await registered_reset(dut)
                        check(dut, ref_valid=0, luma_we=0)
                        break
                if not n:
                    break
            if not n:
                break
