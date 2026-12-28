# Copyright 2026 Mark Gajevskis
# SPDX-License-Identifier: Apache-2.0

from itertools import product
from random import Random

import cocotb
from bench import check, drive, ready, reset, run, start, tick
from cocotb.triggers import Timer

W, H = 6, 5


def test_mb_row_gate() -> None:
    run(__file__, W_MBS=W, H_MBS=H)


@cocotb.test()
async def lookahead(dut: object) -> None:
    rng = Random(87)
    await start(dut)
    for inter in (0, 1):
        for k in range(W * H):
            y, x = divmod(k, W)
            ahead = min(k + 2, W * H - 1) // W
            drive(dut, frame_is_p=inter, core_src_req=1, core_src_mb_x=x, core_src_mb_y=y)
            pairs = list(product(range(H + 1), repeat=2))
            rng.shuffle(pairs)
            for src, ref in pairs:
                drive(dut, src_rows_ready=src, ref_rows_ready=ref)
                await Timer(100, unit="ps")
                rows = min(src, ref) if inter else src
                check(dut, prime_ok=rows > 0, adapter_src_req=rows > ahead)
            drive(dut, src_rows_ready=H, ref_rows_ready=H)
            for _ in range(rng.randrange(4)):
                await tick(dut)
                check(dut, adapter_src_req=1, src_row_release=0, ref_row_release=0)
            drive(dut, adapter_src_valid=1)
            await tick(dut)
            end = x == W - 1
            check(dut, src_row_release=end, ref_row_release=end and inter)
            drive(dut, adapter_src_valid=0, core_src_req=0)
            if end and not ready(rng):
                await reset(dut)
            else:
                await tick(dut)
            check(dut, adapter_src_req=0, src_row_release=0, ref_row_release=0)
