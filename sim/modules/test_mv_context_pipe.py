# Copyright 2026 Mark Gajevskis
# SPDX-License-Identifier: Apache-2.0

from random import Random

import cocotb
from bench import check, drive, reset, run, start, tick
from cocotb.triggers import Timer
from h264_model.motion_vectors import ZERO, predictors

WIDTH = 4


def test_mv_context_pipe() -> None:
    run(__file__, W_MBS=WIDTH)


@cocotb.test()
async def neighbours(dut: object) -> None:
    rng = Random(72)
    rows = Random(73)
    await start(dut)
    for frame in range(8):
        grid = []
        for y in range(32):
            slice_start = y == 0 or (frame >= 5 and rows.randrange(3) == 0)
            drive(dut, query_has_top=not slice_start, mb_has_top=not slice_start)
            await tick(dut)
            grid.append([None] * WIDTH)
            for x in range(WIDTH):
                mv = rng.choice([ZERO, (-67, 19), (67, -19), (rng.randint(-67, 67), rng.randint(-19, 19))])
                left = (rng.randint(-67, 67), rng.randint(-19, 19))
                expected = predictors(grid, x, y, left, slice_start)
                candidate = bool(rng.randrange(4))
                inter = candidate and rng.randrange(4) != 0
                drive(
                    dut,
                    query_mb_x=x,
                    query_left_mv_x=left[0],
                    query_left_mv_y=left[1],
                    src_accept=1,
                    src_candidate=candidate,
                    src_mv_x=mv[0],
                    src_mv_y=mv[1],
                    accept=not candidate,
                    mb_x=x,
                    inter=0,
                )
                await Timer(1, unit="ns")
                for i, axis in enumerate("xy"):
                    check(
                        dut,
                        **{
                            "query_mvp_" + axis: expected.search[i] & 65535,
                            "skip_mv_" + axis: expected.skip[i] & 65535,
                            "effective_mv_" + axis: mv[i] & 65535 if candidate else 0,
                            "mvd_" + axis: (mv[i] - expected.coded[i]) & 65535 if candidate else 0,
                        },
                    )
                await tick(dut)
                drive(dut, src_accept=0, accept=0)
                if candidate:
                    if frame == 0 and y >= 3:
                        await reset(dut)
                        break
                    # Query the following position before the coding decision overwrites the left entry.
                    if x + 1 < WIDTH:
                        drive(dut, query_mb_x=x + 1, query_left_mv_x=mv[0], query_left_mv_y=mv[1])
                        await Timer(1, unit="ns")
                        qx, qy = predictors(grid, x + 1, y, mv, slice_start).search
                        check(dut, query_mvp_x=qx & 65535, query_mvp_y=qy & 65535)
                    for _ in range(rng.randrange(4)):
                        await tick(dut)
                    drive(dut, accept=1, inter=inter, inter_mv_x=mv[0], inter_mv_y=mv[1])
                    await tick(dut)
                    drive(dut, accept=0)
                grid[y][x] = mv if inter else None
                await tick(dut)
            else:
                continue
            break
        if frame:
            drive(dut, frame_start=1)
            await tick(dut)
            drive(dut, frame_start=0)
