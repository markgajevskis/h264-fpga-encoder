# Copyright 2026 Mark Gajevskis
# SPDX-License-Identifier: Apache-2.0

import cocotb
import numpy as np
from bench import check, clock, drive, pack, registered_reset, run, tick
from cocotb.triggers import Timer


def test_subpel_sad_array() -> None:
    run(__file__)


@cocotb.test()
async def sums(dut: object) -> None:
    rng = np.random.default_rng(59)
    await clock(dut)
    await registered_reset(dut)
    drive(dut, src_ok=1)
    for n in range(12):
        src = rng.integers(256, size=(16, 16))
        region = rng.integers(256, size=(16, 48))
        blocks = rng.integers(256, size=(8, 16, 16))
        if n < 3:
            src.fill(255 if n == 1 else 0)
            region.fill(255 - src[0, 0])
            blocks.fill(255 - src[0, 0])
        drive(dut, clear=1)
        await tick(dut)
        drive(dut, clear=0)
        for mode, (count, latency) in enumerate([(8, 6), (16, 7), (64, 4), (64, 4)]):
            index = (35 if n % 2 else 0) if not mode else n % 5
            stage = int(mode == 3)
            for cycle in range(count + latency):
                send = cycle < count
                drive(dut, cmd_valid=send and mode < 2, hq_valid=send and mode >= 2)
                if mode < 2:
                    stride = 1 if mode else 2
                    if send:
                        drive(
                            dut,
                            cmd_full=mode,
                            cmd_index=index,
                            cmd_row=cycle,
                            win_side=pack(region[stride * cycle, 32::2], 8),
                        )
                    if 2 <= cycle < count + 2:
                        drive(dut, rot_bytes=pack(region[stride * (cycle - 2), :22], 8))
                elif send:
                    row, col = divmod(cycle, 4)
                    if stage:
                        col = 3 - col
                    data = blocks[:, row, 4 * col : 4 * col + 4].ravel()
                    drive(
                        dut,
                        hq_ordinal=cycle,
                        hq_col=col,
                        hq_stage=stage,
                        half_rows=pack(data, 8),
                        quarter_avg=pack(255 - data, 8),
                    )
                await Timer(1, unit="ns")
                addr = int(dut.src_rd_row.value)
                await tick(dut)
                drive(dut, src_row=pack(src[addr], 8))
                due = cycle == count + latency - 2
                check(
                    dut,
                    dec_valid=due and mode == 0,
                    full_valid=due and mode == 1,
                    ref_valid=due and mode >= 2,
                )
                if due and mode == 0:
                    sums = [
                        np.abs(src[::2, ::2] - region[::2, x : x + 16 : 2]).sum() for x in [*range(8), 32]
                    ]
                    check(dut, dec_batch=index, dec_sads=pack(sums, 14))
                elif due and mode == 1:
                    check(dut, full_index=index, full_sad=np.abs(src - region[:, :16]).sum())
                elif due:
                    check(dut, ref_stage=stage, ref_sads=pack(np.abs(blocks - src).sum(axis=(1, 2)), 17))
                if n == 0 and cycle == 7:
                    drive(dut, cmd_valid=0, hq_valid=0)
                    await registered_reset(dut)
                    break
