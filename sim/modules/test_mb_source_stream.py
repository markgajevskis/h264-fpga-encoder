# Copyright 2026 Mark Gajevskis
# SPDX-License-Identifier: Apache-2.0

from collections import deque
from random import Random

import cocotb
import numpy as np
import pytest
from bench import Source, check, drive, ready, reset, run, start, tick
from cocotb.triggers import Timer

W, H = 4, 3


@pytest.mark.parametrize("crop", range(0, 16, 2))
def test_mb_source_stream(crop: int) -> None:
    run(__file__, W_MBS=W, H_MBS=H, CROP_BOTTOM=crop)


@cocotb.test()
async def leases(dut: object) -> None:
    rng = Random(87)
    pixels = np.random.default_rng(42)
    planes = tuple(pixels.integers(256, size=(s * H, s * W)) for s in (16, 8, 8))
    source = Source(planes, int(dut.CROP_BOTTOM.value))
    await start(dut)
    drive(dut, src_req=1, src_mb_idx=1, src_mb_x=1)
    await tick(dut)
    check(dut, req_order_violation_q=1, src_valid=0)
    drive(dut, src_req=0)
    for _ in range(64):
        await tick(dut)
    await reset(dut)
    check(dut, req_order_violation_q=0, src_bundle_ready=0)
    drive(dut, frame_start=1)
    await tick(dut)
    drive(dut, frame_start=0)
    for t in range(262):
        check(dut, src_bundle_ready=t >= 130, src_valid=0)
        if dut.prime_done.value:
            assert source.count == 256
            check(dut, next_bundle_ready=1)
            break
        await source.step(dut)
    else:
        raise AssertionError("priming timeout")
    leased = deque()
    for n in range(W * H):
        y, x = divmod(n, W)
        slot = n % 4
        drive(dut, src_req=1, src_mb_x=x, src_mb_y=y, src_mb_idx=n)
        for t in range(200):
            enable = t >= 3 and ready(rng)
            drive(dut, grant_enable=enable)
            await Timer(1, unit="ns")
            grant = enable and bool(dut.src_bundle_ready.value)
            check(dut, src_valid=grant, src_slot=slot, req_order_violation_q=0)
            await source.step(dut)
            check(dut, prime_done=0)
            if grant:
                break
        else:
            raise AssertionError("grant timeout")
        drive(dut, src_req=0)
        leased.append(n)
        words = source.words(n)
        other = leased[0]
        luma = source.words(other)
        for i, word in enumerate(words):
            j = rng.randrange(64)
            drive(
                dut,
                src_rd_addr=slot * 128 + i,
                current_rd_slot=other % 4,
                current_rd_row=j // 4,
                current_rd_first=4 * (j % 4),
            )
            await source.step(dut)
            check(dut, src_rd_data=word, current_rd_data=luma[j])
        if len(leased) == 4:
            assert source.count == 128 * (n + 1)
            drive(dut, src_release=1, src_release_slot=leased.popleft() % 4)
            await source.step(dut)
            drive(dut, src_release=0)
    while leased:
        drive(dut, src_release=1, src_release_slot=leased.popleft() % 4)
        await source.step(dut)
    assert source.count == 128 * W * H
    check(dut, ry_valid=0, rc_valid=0, src_valid=0, req_order_violation_q=0)
