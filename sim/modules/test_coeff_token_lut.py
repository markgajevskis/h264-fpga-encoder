# Copyright 2026 Mark Gajevskis
# SPDX-License-Identifier: Apache-2.0

from itertools import product
from random import Random

import cocotb
from bench import check, drive, run
from cocotb.triggers import Timer
from h264_model import cavlc_tables as tables


def test_coeff_token_lut() -> None:
    run(__file__)


@cocotb.test()
async def all_entries(dut: object) -> None:
    columns = [
        tables.COEFF_TOKEN_NC_LT_2,
        tables.COEFF_TOKEN_NC_LT_4,
        tables.COEFF_TOKEN_NC_LT_8,
        tables.COEFF_TOKEN_NC_GE_8,
        tables.COEFF_TOKEN_CHROMA_DC,
    ]
    cases = list(product(range(8), range(32), range(4)))
    Random(15).shuffle(cases)
    for sel, total, ones in cases:
        drive(dut, nc_sel=sel, total_coeff=total, trailing_ones=ones)
        table = columns[sel] if sel < len(columns) else {}
        length, value = table.get((total, ones), (0, 0))
        await Timer(1, unit="ns")
        check(dut, n_bits=length, code=value)
