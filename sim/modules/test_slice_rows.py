# Copyright 2026 Mark Gajevskis
# SPDX-License-Identifier: Apache-2.0

from random import Random

import cocotb
import pytest
from bench import check, drive, reset, run, start, tick
from h264_model.rows import PictureRows, Row


@pytest.mark.parametrize("height", [3, 45, 68])
def test_slice_rows(height: int) -> None:
    run(__file__, "slice_rows_pkg", H_MBS=height)


def check_row(dut: object, row: Row, following: Row | None = None) -> None:
    """Read the packed flags in declaration order. Lookahead takes one extra clock."""
    flags = int(dut.flags.value)
    assert bool(flags & 32) == row.slice_start
    assert bool(flags & 16) == row.refresh
    assert bool(flags & 8) == row.limit_mv
    assert bool(flags & 4) == row.unfiltered_top
    if following is not None:
        assert bool(flags & 2) == following.slice_start
        assert bool(flags & 1) == following.unfiltered_top


async def picture(
    dut: object, rng: Random, band: int, is_p: bool, spacing: int, refresh: int, interrupt: bool = False
) -> int:
    height = int(dut.H_MBS.value)
    plan = PictureRows(height, spacing, refresh if is_p else 0, band)
    cycle = plan.cycle_length > 0
    count = min(16, plan.cycle_length - 1) if cycle else 0
    drive(dut, frame_start=1, frame_is_p=is_p, frame_slice_rows=spacing, frame_refresh_rows=refresh)
    drive(dut, mb_y=0, advance=0)
    await tick(dut)
    drive(dut, frame_start=0)
    for y, row in enumerate(plan.rows):
        drive(dut, mb_y=y, advance=0)
        check_row(dut, row)
        check(dut, cycle_start=cycle)
        following = plan.rows[y + 1] if y + 1 < height else Row(slice_start=True)
        for delay in range(16 if y == 0 else rng.randint(1, 4)):
            await tick(dut)
            check_row(dut, row, following)
            check(dut, cycle_start=cycle)
            if y or delay == 15:
                check(dut, recovery_count=count)
        if interrupt and y == height // 2:
            await reset(dut)
            check(dut, flags=0, cycle_start=0, recovery_count=0)
            return 0
        if y + 1 < height:
            drive(dut, advance=1)
            await tick(dut)
            check(dut, recovery_count=count)
    return plan.next_start


@cocotb.test()
async def pictures(dut: object) -> None:
    rng = Random(71)
    await start(dut)
    height = int(dut.H_MBS.value)
    band = await picture(dut, rng, 0, True, 2, 1, interrupt=True)
    for refresh in (1, 3, 4, height - 1):
        for _ in range((height + refresh - 1) // refresh):
            band = await picture(dut, rng, band, True, 2, refresh)
    for _ in range(100):
        spacing = rng.choice([0, 1, height, 1023, rng.randrange(height), rng.randrange(1024)])
        refresh = rng.choice([0, 1, height, 1023, rng.randrange(height), rng.randrange(1, 6)])
        band = await picture(dut, rng, band, rng.randrange(6) != 0, spacing, refresh)
