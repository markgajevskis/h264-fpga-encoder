# Copyright 2026 Mark Gajevskis
# SPDX-License-Identifier: Apache-2.0

from bisect import bisect_right
from random import Random

import cocotb
from bench import check, drive, ready, reset, run, start, tick
from h264_model.bitstream import nal


def test_nal_packetizer() -> None:
    run(__file__)


async def send(dut: object, payload: bytes, rng: Random, gaps: bool) -> None:
    expected = nal(1, 2, payload)[5:]
    # An inserted byte does not consume an input. Record the end of each escaped prefix.
    ends = [len(nal(1, 2, payload[:i])) - 5 for i in range(1, len(payload) + 1)]
    sent = seen = 0
    flight = 0
    for _ in range(10 * len(payload) + 10):
        queued = sent - bisect_right(ends, seen)
        check(dut, in_ready=queued < 2)
        flight = 0 if queued < 2 else flight + 1
        valid = sent < len(payload) and flight <= 2 and (not gaps or ready(rng))
        drive(dut, in_valid=valid, in_data=payload[sent] if valid else 255, flush=0)
        sent += valid
        await tick(dut)
        check(dut, out_valid=bool(queued))
        if queued:
            check(dut, out_data=expected[seen])
            seen += 1
        if seen == len(expected):
            break
    assert seen == len(expected) and sent == len(payload)
    await tick(dut)
    check(dut, out_valid=0, in_ready=1)
    drive(dut, flush=1, in_valid=0)
    await tick(dut)
    check(dut, out_valid=0, in_ready=1)


@cocotb.test()
async def escapes(dut: object) -> None:
    await start(dut)
    drive(dut, in_valid=1, in_data=0, flush=0)
    for _ in range(4):
        await tick(dut)
    await reset(dut)
    check(dut, in_ready=1, out_valid=0)
    rng = Random(4)
    await send(dut, bytes(80), rng, False)
    for byte in range(6):
        await send(dut, bytes([0, 0, byte, 255, 0, 0]), rng, False)
    for _ in range(20):
        data = bytes(rng.choice([0, 0, 0, 1, 2, 3, 4, rng.randrange(256)]) for _ in range(100))
        await send(dut, data, rng, True)
