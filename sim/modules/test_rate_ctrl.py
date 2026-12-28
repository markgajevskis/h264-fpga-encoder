# Copyright 2026 Mark Gajevskis
# SPDX-License-Identifier: Apache-2.0

from dataclasses import asdict
from random import Random

import cocotb
from bench import check, drive, ready, reset, run, start, tick
from h264_model.rate_control import BYTE_MAX, RateController, RateSettings

W, H = 8, 5


def test_rate_ctrl() -> None:
    run(__file__, "rate_ctrl_segram", W_MBS=W, H_MBS=H)


async def wait_update(dut: object) -> None:
    for _ in range(250):
        if dut.update_done.value:
            return
        await tick(dut)
    raise AssertionError("picture update timeout")


async def picture(dut: object, rc: RateController, rng: Random, n: int) -> None:
    idr = n % 6 == 0
    gap = 255 if n == 7 else rng.choice([0, 0, 0, 1, 3])
    settings = RateSettings(
        rng.randrange(20, 201),
        rng.randrange(10, 300),
        rng.randrange(20, 400),
        rng.randrange(100, 1100),
        rng.randrange(18, 30),
        rng.randrange(30, 53),
    )
    if n in (1, 2):
        limit = BYTE_MAX if n == 1 else 0
        settings = RateSettings(limit, limit, limit, limit, 63 if n == 2 else 0, 0 if n == 2 else 63)
    initial = rng.choice([0, 63, rng.randrange(20, 52)])
    if n == 0:
        settings = RateSettings(100, 100, 250, 500, 0, 63)
        initial = 0
    rc.leave_out(gap)
    qp = rc.start_picture(idr, settings, initial)
    # The model retains the bit budget after overhead. Status exposes the byte budget before overhead.
    target = settings.idr_target if idr else settings.p_target
    space = settings.buf - rc.fullness - target // 2
    budget = max(target // 8, min(space, 2 * target, target - rc.balance // 4))
    drive(
        dut,
        pic_start=1,
        pic_is_idr=idr,
        pic_gap=gap,
        init_qp=initial,
        **{"set_" + k: v for k, v in asdict(settings).items()},
    )
    await tick(dut)
    drive(dut, pic_start=0)
    for t in range(3000):
        check(dut, update_done=0)
        if dut.start_ready.value:
            assert t >= 175 + 7 * gap
            break
        await tick(dut)
    else:
        raise AssertionError("picture setup timeout")
    check(dut, slice_qp=qp, mb_qp_valid=1)
    rows = []
    size = rng.randrange(1, 370)
    sent = 0
    for row in range(H):
        rows.append(rc.row_qp(row))
        for _ in range(W):
            for _ in range(rng.randrange(3)):
                check(dut, mb_qp_valid=1, mb_qp=rows[-1])
                await tick(dut)
            drive(dut, mb_accept=1)
            check(dut, mb_qp_valid=1, mb_qp=rows[-1])
            await tick(dut)
            drive(dut, mb_accept=0)
        if row == H - 1 and n % 2:
            drive(dut, au_byte=1)
            for _ in range(size):
                await tick(dut)
            drive(dut, au_byte=0, au_done=1)
            await tick(dut)
            drive(dut, au_done=0)
            sent = size
        for col in range(W):
            if not ready(rng) and col < W - 4:
                await tick(dut)
            index = row * W + col
            a, b = rng.randrange(32), rng.randrange(110)
            if n == 1:
                a = b = 65535
            if n % 5 == 0:
                a = b = 0
            rc.report_macroblock(index, a + b)
            drive(dut, stats_valid=1, stats_mb_idx=index, stats_bits_header=a, stats_bits_texture=b)
            check(dut, update_done=0)
            await tick(dut)
            drive(dut, stats_valid=0)
        if row < H - 1:
            # Four further reports have followed the required one. Its issue clock is zero.
            for _ in range(5, 16):
                check(dut, mb_qp_valid=0)
                await tick(dut)
            check(dut, mb_qp_valid=1)
    if not sent:
        for i in range(size):
            drive(dut, au_byte=1, au_done=i == size - 1)
            await tick(dut)
        drive(dut, au_byte=0, au_done=0)
    rc.end_picture(size)
    await wait_update(dut)
    check(
        dut,
        st_start_qp=qp,
        st_qp_lo=min(rows),
        st_qp_hi=max(rows),
        st_pic_bytes=size,
        st_target=budget,
        st_f=rc.fullness,
        st_f_hwm=rc.highest_fullness,
        st_guard=rc.guard_rows,
        st_rows_at_max=rc.rows_at_max,
        st_overflow=rc.overflows,
    )


@cocotb.test()
async def feedback(dut: object) -> None:
    rng = Random(464)
    await start(dut)
    rc = RateController(W, H)
    await wait_update(dut)
    for n in range(24):
        if n in (0, 11):
            drive(dut, pic_start=1)
            await tick(dut)
            drive(dut, pic_start=0)
            for _ in range(64):
                await tick(dut)
            if n:
                drive(dut, rc_reset=1)
                await tick(dut)
                drive(dut, rc_reset=0)
            else:
                await reset(dut)
            rc.reset()
            await wait_update(dut)
            check(dut, start_ready=0, mb_qp_valid=0)
        if n == 18:
            drive(dut, st_clear=1)
            await tick(dut)
            drive(dut, st_clear=0)
            rc.clear_counters()
        await picture(dut, rc, rng, n)
