# Copyright 2026 Mark Gajevskis
# SPDX-License-Identifier: Apache-2.0

from random import Random

import cocotb
from bench import check, clock, drive, pack, registered_reset, run, tick


def test_subpel_src() -> None:
    run(__file__)


@cocotb.test()
async def copies(dut: object) -> None:
    rng = Random(87)
    await clock(dut)
    await registered_reset(dut)
    buffers = {}
    for n in range(14):
        dest, slot = n % 2, n % 4
        words = [0, *[rng.getrandbits(32) for _ in range(62)], 2**32 - 1]
        drive(dut, copy_start=1, copy_buf=dest, copy_slot=slot)
        await tick(dut)
        drive(dut, copy_start=0, copy_slot=0, copy_buf=0)
        buffers.pop(dest, None)
        for k in range(65):
            check(dut, copy_done=0, buf_valid=sum(1 << b for b in buffers))
            if k < 64:
                check(dut, current_rd_slot=slot, current_rd_row=k // 4, current_rd_first=4 * (k % 4))
            if n in (2, 6) and k == 63:
                if n == 2:
                    await registered_reset(dut)
                else:
                    drive(dut, clear=1)
                    await tick(dut)
                    drive(dut, clear=0)
                buffers.clear()
                check(dut, copy_done=0, buf_valid=0, rd_ok=0)
                break
            b, row = rng.randrange(2), rng.randrange(16)
            drive(dut, rd_buf=b, rd_row=row)
            await tick(dut)
            check(dut, rd_ok=b in buffers)
            if b in buffers:
                check(dut, rd_data=buffers[b][row])
            if k < 64:
                drive(dut, current_rd_data=words[k])
        else:
            buffers[dest] = [pack(words[i : i + 4], 32) for i in range(0, 64, 4)]
            check(dut, copy_done=1, buf_valid=sum(1 << b for b in buffers))
            for row, data in enumerate(buffers[dest]):
                drive(dut, rd_buf=dest, rd_row=row)
                await tick(dut)
                check(dut, copy_done=0, rd_ok=1, rd_data=data)
