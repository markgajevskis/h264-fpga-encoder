# Copyright 2026 Mark Gajevskis
# SPDX-License-Identifier: Apache-2.0

from collections import deque
from random import Random

import cocotb
from bench import check, drive, ready, reset, run, start, tick


def test_bs_out_axis() -> None:
    run(__file__, DEPTH=16, HOLD_FREE=6)


@cocotb.test()
async def packets(dut: object) -> None:
    rng = Random(87)
    await start(dut)
    for count in range(1, 21):
        drive(dut, out_valid=1, out_data=count, m_tready=0, done=0)
        await tick(dut)
        check(dut, m_tvalid=count >= 3, entropy_release_hold=count >= 14, fault=count >= 19)
        if count >= 3:
            check(dut, m_tdata=1, m_tlast=0)
    await reset(dut)
    check(dut, m_tvalid=0, entropy_release_hold=0, fault=0)
    drive(dut, out_valid=0, done=1)
    await tick(dut)
    check(dut, fault=1)
    drive(dut, done=0)
    await tick(dut)
    check(dut, fault=1)
    await reset(dut)
    queue = deque()
    stalled = False

    async def beat(value: int | None = None, last: bool = False, separate: bool = False) -> None:
        nonlocal stalled
        take = ready(rng)
        drive(dut, out_valid=value is not None, done=separate or last, out_data=value or 0, m_tready=take)
        check(dut, fault=0)
        if stalled:
            check(dut, m_tvalid=1)
        stalled = bool(dut.m_tvalid.value) and not take
        if dut.m_tvalid.value:
            data, end = queue[0]
            check(dut, m_tdata=data, m_tlast=end)
            if take:
                queue.popleft()
        if value is not None:
            queue.append((value, last))
        if separate:
            data, end = queue.pop()
            assert not end
            queue.append((data, True))
        await tick(dut)

    for i in range(60):
        data = [0] if i % 7 == 0 else [255, *rng.randbytes(rng.randrange(1, 60))]
        for j, value in enumerate(data):
            if len(queue) > 10:
                for _ in range(12):
                    await beat()
            if not ready(rng):
                await beat()
            await beat(value, j == len(data) - 1 and i % 2 == 0)
        if i % 2:
            for _ in range(rng.randrange(4)):
                await beat()
            await beat(separate=True)
    for _ in range(64):
        await beat()
    assert not queue
    check(dut, m_tvalid=0, fault=0, entropy_release_hold=0)
