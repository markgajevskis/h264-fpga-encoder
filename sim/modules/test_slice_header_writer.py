# Copyright 2026 Mark Gajevskis
# SPDX-License-Identifier: Apache-2.0

from random import Random

import cocotb
import pytest
from bench import bits, check, drive, reset, run, start, tick
from h264_model.slice_header import slice_header


@pytest.mark.parametrize("width", [12, 13])
def test_slice_header_writer(width: int) -> None:
    run(__file__, "expgolomb_ue", "expgolomb_se", "bit_chunker", ADDR_W=width)


async def emit(
    dut: object, is_p: bool, num: int, pic_id: int, delta: int, address: int, unfiltered: bool
) -> None:
    expected = bits(slice_header(is_p, num, pic_id, delta, address, unfiltered))
    mask = (1 << len(dut.first_mb_in_slice)) - 1
    done = (14 if is_p else 17 + int(pic_id == 15)) + int(abs(delta) >= 8)
    if address:
        length = 2 * (address + 1).bit_length() - 1
        done += 2 + (length + 7) // 8
    drive(dut, start=1, frame_is_p=is_p, frame_num=num, idr_pic_id=pic_id, slice_qp_delta=delta)
    drive(dut, first_mb_in_slice=address, unfiltered_top=unfiltered)
    # Each falling edge samples the write for the upcoming rising edge.
    for cycle in range(1, done + 1):
        await tick(dut)
        drive(dut, start=0, frame_is_p=not is_p, frame_num=0, idr_pic_id=0, slice_qp_delta=0)
        drive(dut, first_mb_in_slice=address ^ mask, unfiltered_top=not unfiltered)
        check(dut, done=cycle == done)
        if cycle <= 3 or cycle >= done - 1:
            check(dut, wr_valid=cycle in (3, done - 1))
        if dut.wr_valid.value:
            n, data = int(dut.wr_n.value), int(dut.wr_data.value)
            assert 1 <= n <= 8
            assert expected[:n] == f"{data:0{n}b}"
            expected = expected[n:]
    assert not expected


@cocotb.test()
async def headers(dut: object) -> None:
    await start(dut)
    drive(dut, first_mb_in_slice=4095, unfiltered_top=1)
    drive(dut, start=1, frame_is_p=0, frame_num=0, idr_pic_id=15, slice_qp_delta=-51)
    await tick(dut)
    drive(dut, start=0)
    for _ in range(4):
        await tick(dut)
    await reset(dut)
    check(dut, done=0, wr_valid=0)
    rng = Random(53)
    limit = 1 << int(dut.ADDR_W.value)
    extra = (4096, 8159, 8191) if limit == 8192 else ()
    for delta in range(-51, 52):
        for address in (0, 1, 2, 3, 4095, *extra, rng.randrange(limit)):
            for unfiltered in (False, True):
                await emit(dut, False, rng.randrange(16), delta % 16, delta, address, unfiltered)
                await emit(dut, True, delta % 16, rng.randrange(16), delta, address, unfiltered)
    await tick(dut)
    check(dut, done=0, wr_valid=0)
