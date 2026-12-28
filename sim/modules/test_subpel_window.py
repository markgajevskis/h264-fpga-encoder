# Copyright 2026 Mark Gajevskis
# SPDX-License-Identifier: Apache-2.0

from random import Random

import cocotb
from bench import check, clock, drive, ready, registered_reset, run, tick


def test_subpel_window() -> None:
    run(__file__)


@cocotb.test()
async def selected_bytes(dut: object) -> None:
    rng = Random(76)
    await clock(dut)
    await registered_reset(dut)
    rows = [*range(30), *range(32, 46), *range(48, 62)]
    memory = {addr: bytearray(rng.randbytes(80)) for addr in rows}
    memory[0][:16] = bytes(16)
    memory[29][64:] = bytes([255]) * 16
    for addr, data in memory.items():
        for col in range(5) if addr < 30 else range(1, 4):
            value = int.from_bytes(data[16 * col : 16 * col + 16], "little")
            drive(dut, wr_en=1, wr_addr=addr, wr_col=col, wr_data=value)
            await tick(dut)
    drive(dut, wr_en=0, rd_en=1, rd_addr=0, rd_tag=0)
    await tick(dut)
    drive(dut, rd_en=0, clear=1, wr_en=1, wr_addr=0, wr_col=2, wr_data=0)
    await tick(dut)
    check(dut, rd_valid=0)
    drive(dut, clear=0, wr_en=0, rd_en=1)
    await tick(dut)
    drive(dut, rd_en=0)
    await registered_reset(dut)
    check(dut, rd_valid=0)
    pending = None
    held = 0
    requests = [(a, s) for a in rows for s in (range(48) if a < 30 else range(3, 30))]
    rng.shuffle(requests)
    while requests or pending:
        enable = bool(requests) and ready(rng)
        drive(dut, rd_en=enable, wr_en=0)
        if enable:
            addr, shift = requests.pop()
            tag = rng.getrandbits(15) << 6 | shift
            drive(dut, rd_addr=addr, rd_tag=tag)
            # Finish a centre-column write on the request edge, one clock before the RAM read.
            if (not pending or pending[0] != addr) and rng.randrange(4) == 0:
                value = rng.randbytes(16)
                memory[addr][32:48] = value
                drive(dut, wr_en=1, wr_addr=addr, wr_col=2, wr_data=int.from_bytes(value, "little"))
        await tick(dut)
        check(dut, rd_valid=pending is not None)
        if pending:
            a, s, t = pending
            check(dut, rd_tag_out=t)
            held = int(dut.rd_data.value)
            actual = held.to_bytes(80, "little")
            span = slice(13 + s, min(35 + s, 67 if a < 30 else 64))
            assert actual[span] == memory[a][span]
            if s == 27:
                assert actual[48:64:2] == memory[a][48:64:2]
        else:
            check(dut, rd_data=held)
        pending = (addr, shift, tag) if enable else None
