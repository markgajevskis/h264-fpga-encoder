# Copyright 2026 Mark Gajevskis
# SPDX-License-Identifier: Apache-2.0

from random import Random

import cocotb
from bench import check, drive, run
from cocotb.triggers import Timer
from h264_model.bitstream import BitWriter


def test_expgolomb_se() -> None:
    run(__file__)


@cocotb.test()
async def all_words(dut: object) -> None:
    words = list(range(-32768, 32768))
    Random(10).shuffle(words)
    for value in words:
        writer = BitWriter()
        writer.se(value)
        drive(dut, value=value)
        await Timer(1, unit="ns")
        length = writer.length
        writer.write_bits(-length % 8, 0)
        check(dut, n_bits=length, code=int.from_bytes(writer.data, "big") >> (-length % 8))
