# Copyright 2026 Mark Gajevskis
# SPDX-License-Identifier: Apache-2.0

from random import Random

import cocotb
import numpy as np
import pytest
from bench import (
    SEARCH_MODULES,
    Source,
    block_words,
    check,
    drive,
    pack,
    ready,
    reset,
    run,
    sample,
    start,
    tick,
)
from cocotb.triggers import Timer
from h264_model.interpolation import Reference, chroma_block
from h264_model.motion_search import WEIGHT, search
from h264_model.motion_vectors import ZERO, predictors
from h264_model.rows import PictureRows, Row

W, H = 4, 3


@pytest.mark.parametrize("crop", [0, 8])
def test_ref_mb_source_stream(crop: int) -> None:
    modules = ("slice_rows_pkg", "slice_rows", "mb_source_stream", "p16_subpel_search", *SEARCH_MODULES)
    run(__file__, *modules, W_MBS=W, H_MBS=H, CROP_BOTTOM=crop)


async def picture(
    dut: object, inter: bool, spacing: int, refresh: int, band: int, abort: bool = False
) -> int:
    plan = PictureRows(H, spacing, refresh if inter else 0, band)
    drive(dut, frame_slice_rows=spacing, frame_refresh_rows=refresh)
    rng = Random(64)
    pixels = np.random.default_rng(42)
    planes = tuple(pixels.integers(256, size=(s * H, s * W)) for s in (16, 8, 8))
    ref = Reference(planes[0])
    memory = [pack(word, 8) for plane in planes for word in plane.reshape(-1, 16)]
    current = tuple(pixels.integers(256, size=p.shape) for p in planes)
    current[0][:16, :16] = ref.block(0, 0, (12, 4))
    src = Source(current, int(dut.CROP_BOTTOM.value))
    grid = [[None] * W for _ in range(H)]
    base = 51 if inter else 0
    # Hold the first search until both source blocks are buffered. I pictures need no reference.
    drive(dut, frame_start=1, frame_is_p=inter, base_qp=base, reference_valid=1, src_req=0, ref_ready=0)
    await tick(dut)
    drive(dut, frame_start=0, base_qp=31, frame_is_p=not inter)
    first = None
    requests = primes = cycle = 0
    resume, late = 300, False

    async def step() -> None:
        nonlocal first, requests, primes, cycle, resume, late
        check(dut, fault=0, source_order_fault=0)
        primes += int(dut.prime_done.value)
        request = int(dut.ref_rd_valid.value)
        if request:
            assert inter and cycle >= resume
            if first is None:
                first = cycle
                assert not late or first == resume + 4
                late = False
            plane, row, col = sample(dut, "ref_rd_plane", "ref_rd_row", "ref_rd_col")
            stride = W // 2 if plane else W
            assert row < H * (8 if plane else 16) and col < stride
            addr = (0, 16, 20)[plane] * W * H + row * stride + col
            requests += 1
            # Between two rows the reference arrives late. The next search waits for nothing else.
            if requests == 234 and n % W == W - 1:
                resume, late = cycle + 600, True
        check(dut, ref_rd_last=request and requests == 234)
        await src.step(dut)
        drive(dut, ref_rd_data_valid=request, ref_rd_beat=memory[addr] if request else 0)
        cycle += 1
        drive(dut, ref_ready=inter and cycle >= resume)

    qp = 0
    predictor = ZERO
    drive(dut, lambda_qp_valid=1, lambda_qp=qp, mv_query_mvp_x=0, mv_query_mvp_y=0)
    for n in range(W * H):
        y, x = divmod(n, W)
        row = plan.rows[y]
        following = plan.rows[y + 1] if y + 1 < H else Row(slice_start=True)
        candidate = inter and not row.refresh
        block = src.planes[0][16 * y : 16 * y + 16, 16 * x : 16 * x + 16]
        mv, sad = ZERO, 0
        if inter:
            mv, sad = search(ref, x * 16, y * 16, block, predictor, WEIGHT[qp], row.limit_mv)
        drive(
            dut,
            src_mb_idx=n,
            src_mb_x=x,
            src_mb_y=y,
        )
        for t in range(1400):
            # Keep predictor slot zero leased through the following search and into its next use.
            release = inter and n == 2 and t == 600
            drive(dut, src_req=t >= 3, pred_release=release, pred_release_slot=0)
            await Timer(1, unit="ns")
            check(dut, mv_query_mb_x=x, mv_query_has_top=not row.slice_start)
            if abort and t == 510:
                drive(dut, src_req=0)
                await reset(dut)
                check(dut, fault=0, src_valid=0)
                return 0
            if dut.src_valid.value:
                flags = pack(
                    [
                        following.unfiltered_top,
                        following.slice_start,
                        row.unfiltered_top,
                        row.limit_mv,
                        row.refresh,
                        row.slice_start,
                    ],
                    1,
                )
                check(
                    dut,
                    src_flags=flags,
                    cycle_start=plan.cycle_length > 0,
                    recovery_count=max(0, plan.cycle_length - 1),
                    src_slot=n % 4,
                    src_candidate=candidate,
                    src_requested_qp=base,
                    src_p16_y_sad=sad if candidate else 0,
                    src_mv_l0_x_qpel=mv[0] & 65535 if candidate else 0,
                    src_mv_l0_y_qpel=mv[1] & 65535 if candidate else 0,
                )
                if inter:
                    check(
                        dut,
                        src_pred_slot=n % 2,
                        mv_query_left_mv_x=mv[0] & 255,
                        mv_query_left_mv_y=mv[1] & 63,
                    )
                    assert first is not None and requests == 234
                    if n != 2:
                        assert cycle == first + 657
                    else:
                        assert cycle > first + 657
                await step()
                break
            await step()
        else:
            raise AssertionError("grant timeout")
        requests = 0
        first = None
        drive(dut, src_req=0)
        grid[y][x] = mv if candidate and ready(rng) else None
        # The next search can capture its inputs while the core reads this slot.
        if n + 1 < W * H:
            ny, nx = divmod(n + 1, W)
            qp = rng.choice([0, 51, rng.randrange(52)])
            predictor = predictors(grid, nx, ny, mv, plan.rows[ny].slice_start).search
            drive(dut, lambda_qp=qp, mv_query_mvp_x=predictor[0], mv_query_mvp_y=predictor[1])
        prediction = block_words(
            (
                ref.block(x * 16, y * 16, mv),
                chroma_block(planes[1], x * 8, y * 8, mv),
                chroma_block(planes[2], x * 8, y * 8, mv),
            )
        )
        for k, word in enumerate(src.words(n)):
            drive(
                dut,
                src_rd_addr=128 * (n % 4) + k,
                pred_rd_addr=128 * (n % 2) + k,
                p_decided=candidate and k == 11,
            )
            await step()
            check(dut, src_rd_data=word)
            if inter:
                check(dut, pred_rd_data=prediction[k])
        drive(
            dut, src_release=1, src_release_slot=n % 4, pred_release=inter and n != 0, pred_release_slot=n % 2
        )
        await step()
        drive(dut, src_release=0, pred_release=0)
    assert src.count == 128 * W * H and primes == 1
    check(dut, fault=0, src_valid=0, ref_rd_valid=0)
    return plan.next_start


@cocotb.test()
async def candidates(dut: object) -> None:
    await start(dut)
    drive(dut, frame_start=1, frame_is_p=1, reference_valid=0)
    await tick(dut)
    check(dut, fault=1)
    band = await picture(dut, True, 2, 1, 0, abort=True)
    for spacing in (2, 0, 1, H):
        band = await picture(dut, True, spacing, 1, band)


@cocotb.test()
async def restart(dut: object) -> None:
    await start(dut)
    band = 0
    for inter, spacing, refresh in (
        (True, 2, 2),
        (False, 1, 2),
        (True, H, 2),
        (True, 0, 0),
        (True, 2, 2),
        (False, 0, 0),
    ):
        band = await picture(dut, inter, spacing, refresh, band)
