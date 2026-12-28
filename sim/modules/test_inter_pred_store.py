# Copyright 2026 Mark Gajevskis
# SPDX-License-Identifier: Apache-2.0

from random import Random

import cocotb
from bench import check, drive, pack, ready, reset, run, start, tick, unsigned
from cocotb.triggers import Timer


def test_inter_pred_store() -> None:
    run(__file__)


@cocotb.test()
async def replay(dut: object) -> None:
    rng = Random(72)
    await start(dut)
    ram = [rng.getrandbits(32) for _ in range(256)]
    ram[0], ram[223] = 0, 2**32 - 1

    async def memory() -> None:
        await Timer(1, unit="ns")
        data = ram[int(dut.pred_rd_addr.value)]
        await tick(dut)
        drive(dut, pred_rd_data=data)

    for n in range(6):
        slot = n % 2
        drive(dut, slot=slot, start=0)
        await memory()
        check(dut, pred_rd_addr=slot * 128, done=0, pred_valid=0)
        drive(dut, start=1)
        await memory()
        drive(dut, start=0)
        k = 0
        for cycle in range(300):
            take = 1 if n == 1 else ready(rng)
            drive(dut, pred_ready=take)
            await Timer(1, unit="ns")
            check(
                dut,
                pred_valid=1,
                pred_plane=int(k >= 64) + int(k >= 80),
                pred_beat_next=min(k + take, 95),
                done=0,
            )
            assert pack(unsigned(dut.pred_px), 8) == ram[128 * slot + k]
            if n == 0 and cycle == 47:
                await reset(dut)
                check(dut, pred_valid=0, done=0)
                break
            await memory()
            k += take
            if k == 96:
                check(dut, done=1, pred_valid=0)
                break
        if n:
            assert k == 96
