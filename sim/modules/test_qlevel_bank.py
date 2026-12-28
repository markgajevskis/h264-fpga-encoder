# Copyright 2026 Mark Gajevskis
# SPDX-License-Identifier: Apache-2.0

from random import Random

import cocotb
from bench import check, drive, lanes, reset, run, signed, start, tick


def test_qlevel_bank() -> None:
    run(__file__)


@cocotb.test()
async def ownership(dut: object) -> None:
    rng = Random(21)
    await start(dut)
    a, b = {}, {}

    async def access(
        index: int,
        rows: list[int],
        mask: int = 0,
        *,
        enable: bool = True,
        handoff: bool = False,
        release: bool = False,
        read: bool = False,
        violation: bool = False,
    ) -> None:
        data = [rng.randint(-32768, 32767) for _ in range(4)]
        if index == 0:
            data = [-32768, 32767, 0, 1]
        drive(
            dut,
            handoff=handoff,
            entropy_release=release,
            a_we=enable,
            a_rd=read,
            a_lane_we=mask,
            b_index=index,
        )
        lanes(dut.a_row, rows)
        lanes(dut.a_wdata, data)
        await tick(dut)
        check(dut, ownership_violation_q=violation)
        if index in b:
            assert dut.b_rdata.value.to_signed() == b[index]
        for lane, value in enumerate(signed(dut.a_rdata)):
            addr = 4 * rows[lane] + lane
            if addr in a:
                assert a[addr] == value
            if enable and mask & (1 << lane) and not handoff:
                a[addr] = data[lane]

    for _ in range(2):
        for row in range(100):
            await access(row, [row] * 4, 15)
        await access(0, [0] * 4, handoff=True)
        a, b = b, a
        await access(1, [1] * 4, handoff=True, violation=True)
        await access(2, [2] * 4, violation=True)
        await access(3, [3] * 4, handoff=True, release=True)

    for i in range(400):
        await access(
            i, [rng.randrange(100) for _ in range(4)], rng.randrange(16), enable=bool(i % 3), read=i % 3 == 0
        )
    await access(399, [99] * 4, 15, handoff=True, violation=True)
    a, b = b, a
    for i in range(400):
        await access(i, [i // 4] * 4, read=True, violation=True)
    await access(0, [0] * 4, release=True)
    await access(0, [0] * 4, handoff=True, read=True, violation=True)
    a, b = b, a  # This is the fourth exchange. Reset selects the same bank.
    drive(dut, handoff=0, a_we=0, a_rd=0)
    await reset(dut)
    check(dut, ownership_violation_q=0)
    for i in range(400):
        await access(i, [i // 4] * 4, read=True)
