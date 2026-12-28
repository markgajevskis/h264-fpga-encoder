# Copyright 2026 Mark Gajevskis
# SPDX-License-Identifier: Apache-2.0

from random import Random

import cocotb
from bench import check, drive, ready, run
from cocotb.triggers import Timer

DEPTH = 8


def test_axi_async_fifo() -> None:
    run(__file__, WIDTH=16, DEPTH=DEPTH)


async def transfer(dut: object, rng: Random, w: int, r: int, abort: bool) -> None:
    drive(dut, wrst=1, rrst=1, wvalid=0, rready=0, rclk=0, wclk=0)
    await Timer(2, unit="ns")
    check(dut, wready=0, rvalid=0)
    words = [0, 65535, *[rng.getrandbits(16) for _ in range(160)]]
    sent = received = 0
    valid = False
    # Compare against transfer counts visible after two local rising edges.
    writes = [0, 0]
    reads = [0, 0]
    drive(dut, wclk=1, rclk=1)
    await Timer(1, unit="ns")
    drive(dut, wrst=0, rrst=0)
    full = False
    elapsed = 0
    for t in range(1, 10001):
        if t % w and t % r:
            continue
        await Timer(t - elapsed, unit="ns")
        elapsed = t
        write = t % (2 * w) == 0
        read = t % (2 * r) == 0
        check(dut, wready=sent - reads[0] < DEPTH, rvalid=received < writes[0])
        if dut.rvalid.value:
            check(dut, rdata=words[received])
        if not dut.wready.value:
            full = True
            if abort:
                return
        push = write and valid and bool(dut.wready.value)
        pop = read and bool(dut.rvalid.value) and bool(dut.rready.value)
        if write:
            reads = [reads[1], received]
        if read:
            writes = [writes[1], sent]
        if push:
            sent += 1
            valid = False
        if pop:
            received += 1
        if t % w == 0:
            drive(dut, wclk=write)
            if not write:
                valid = sent < len(words) and (valid or ready(rng))
                drive(dut, wvalid=valid, wdata=words[sent] if valid else 0)
        if t % r == 0:
            drive(dut, rclk=read)
            if not read:
                drive(dut, rready=full and ready(rng))
        if received == len(words):
            await Timer(1, unit="ns")
            check(dut, rvalid=0)
            assert full and sent == received
            return
    raise AssertionError("FIFO timeout")


@cocotb.test()
async def crossing(dut: object) -> None:
    rng = Random(72)
    for w, r in [(2, 7), (5, 3), (4, 4), (7, 2)]:
        await transfer(dut, rng, w, r, True)
        await transfer(dut, rng, w, r, False)
