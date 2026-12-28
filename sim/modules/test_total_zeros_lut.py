# Copyright 2026 Mark Gajevskis
# SPDX-License-Identifier: Apache-2.0

from itertools import product
from random import Random

import cocotb
from bench import check, drive, run
from cocotb.triggers import Timer
from h264_model import cavlc_tables as tables


def test_total_zeros_lut() -> None:
    run(__file__)


@cocotb.test()
async def all_entries(dut: object) -> None:
    cases = list(product(range(2), range(32), range(16)))
    Random(20).shuffle(cases)
    for chroma, total, zeros in cases:
        drive(dut, is_chroma_dc=chroma, total_coeff=total, total_zeros=zeros)
        table = tables.TOTAL_ZEROS_CHROMA_DC if chroma else tables.TOTAL_ZEROS_LUMA
        length, value = table.get((total, zeros), (0, 0))
        await Timer(1, unit="ns")
        check(dut, n_bits=length, code=value)
