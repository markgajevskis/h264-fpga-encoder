# Copyright 2026 Mark Gajevskis
# SPDX-License-Identifier: Apache-2.0

from random import Random

import cocotb
from bench import check, drive, reset, rom, run, start, tick
from h264_model.parameter_sets import pps


def test_pps_rom() -> None:
    run(__file__)


@cocotb.test()
async def all_qp(dut: object) -> None:
    await start(dut)
    drive(dut, start=1, qp=51, chroma_qp_offset=-12)
    await tick(dut)
    drive(dut, start=0)
    await tick(dut)
    await reset(dut)
    check(dut, done=0, wr_valid=0)
    qps = list(range(52))
    Random(23).shuffle(qps)
    for qp in qps:
        for offset in range(-12, 13):
            payload = pps(qp, offset)[5:]
            await rom(dut, payload, len(payload) + 8, qp=qp, chroma_qp_offset=offset)
    await tick(dut)
    check(dut, done=0, wr_valid=0)
