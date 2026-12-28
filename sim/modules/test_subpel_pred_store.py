# Copyright 2026 Mark Gajevskis
# SPDX-License-Identifier: Apache-2.0

from random import Random

import cocotb
from bench import check, clock, drive, registered_reset, run, tick
from h264_model.scan import CHROMA, LUMA


def test_subpel_pred_store() -> None:
    run(__file__)


@cocotb.test()
async def block_order(dut: object) -> None:
    rng = Random(76)
    await clock(dut)
    await registered_reset(dut)
    memory = {}
    for n in range(6):
        slot = n % 2
        order = list(range(64))
        rng.shuffle(order)
        for k, pos in enumerate(order):
            row, col = divmod(pos, 4)
            y = 128 * slot + 4 * LUMA.index((row // 4, col)) + row % 4
            plane, r = divmod(k % 32, 16)
            cy, cx = divmod(r, 2)
            c = 128 * slot + 64 + 16 * plane + 4 * CHROMA.index((cy // 4, cx)) + cy % 4
            yd, cd = rng.getrandbits(32), rng.getrandbits(32)
            if k == 0:
                yd, cd = 0, 2**32 - 1
            read = c if k < 32 and n >= 4 else y
            drive(
                dut,
                wr_slot=slot,
                luma_we=1 << col,
                luma_row=row,
                luma_data=yd,
                chroma_we=1 << cx if k < 32 else 0,
                chroma_plane=plane,
                chroma_row=cy,
                chroma_data=cd,
                pred_rd_addr=read,
            )
            await tick(dut)
            if read in memory:
                check(dut, pred_rd_data=memory[read])
            memory[y] = yd
            if k < 32:
                memory[c] = cd
        drive(dut, luma_we=0, chroma_we=0)
        if n == 3:
            await registered_reset(dut)
            check(dut, pred_rd_data=0)
        for address, word in memory.items():
            drive(dut, pred_rd_addr=address)
            await tick(dut)
            check(dut, pred_rd_data=word)
    assert len(memory) == 192
