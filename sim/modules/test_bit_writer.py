# Copyright 2026 Mark Gajevskis
# SPDX-License-Identifier: Apache-2.0

from random import Random

import cocotb
from bench import check, drive, reset, run, start, tick
from h264_model.bitstream import BitWriter


def test_bit_writer() -> None:
    run(__file__)


@cocotb.test()
async def bytes_and_padding(dut: object) -> None:
    rng = Random(31)
    await start(dut)
    drive(dut, wr_valid=1, wr_n=7, wr_data=255, flush=0)
    await tick(dut)
    await reset(dut)
    check(dut, byte_valid=0)
    writer = BitWriter()
    cases = [(8, 0, False), (8, 255, False), (0, 0, True)]
    for n in range(1, 9):
        cases.extend([(n, 255, False), (8, 255, True)])
    cases.extend((rng.randrange(9), rng.randrange(256), rng.randrange(15) == 0) for _ in range(800))
    for n, data, flush in [*cases, (0, 0, True), (0, 0, False)]:
        drive(dut, wr_valid=n > 0, wr_n=n, wr_data=data, flush=flush)
        if flush:
            writer.write_bits(-writer.length % 8, 0)
        else:
            writer.write_bits(n, data % (1 << n))
        await tick(dut)
        check(dut, byte_valid=len(writer.data))
        if writer.data:
            check(dut, byte_data=writer.data.pop())
    assert writer.length % 8 == 0
