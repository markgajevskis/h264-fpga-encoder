# Copyright 2026 Mark Gajevskis
# SPDX-License-Identifier: Apache-2.0

from collections import Counter

import cocotb
import numpy as np
from bench import SEARCH_MODULES, block_words, check, clock, drive, pack, registered_reset, run, sample, tick
from h264_model.interpolation import Reference, chroma_block
from h264_model.motion_search import search
from h264_model.rows import PictureRows

W, H = 4, 3


def test_p16_subpel_search() -> None:
    run(
        __file__,
        *SEARCH_MODULES,
        W_MBS=W,
        H_MBS=H,
    )


def window(x: int, y: int) -> Counter[tuple[int, int, int]]:
    """Count all 16-byte reads, including repeated beats at the picture edges."""
    offsets = Counter()
    for plane, size, margin, radius in [(0, 16, 7, 2), (1, 8, 3, 1), (2, 8, 3, 1)]:
        stride = W * size // 16
        for line in range(y * size - margin, (y + 1) * size + margin):
            row = min(max(line, 0), H * size - 1)
            for beat in range(x * size // 16 - radius, x * size // 16 + radius + 1):
                col = min(max(beat, 0), stride - 1)
                offsets[plane, row, col] += 1
    return offsets


async def job(
    dut: object,
    n: int,
    sources: list[list[int]],
    cache: list[int],
    ref: Reference,
    cb: np.ndarray,
    cr: np.ndarray,
    source: np.ndarray,
    limit_mv: bool,
    abort: bool,
) -> None:
    y, x = divmod(n, W)
    slot = n % 2
    pred = [(0, 0), (-67, 19), (67, -19)][n % 3]
    # A large weight makes the choice sensitive to the predictor on the noisy blocks.
    if n == 2:
        pred = (24, 0)
    weight = 91 if n in (2, 6) else 1
    mv, sad = search(ref, x * 16, y * 16, source, pred, weight, limit_mv)
    if x in (0, W - 1) and y in (0, H - 1):
        assert mv == (67 if not x else -67, 19 if not y else -19)
    expected = block_words(
        (
            ref.block(16 * x, 16 * y, mv),
            chroma_block(cb, 8 * x, 8 * y, mv),
            chroma_block(cr, 8 * x, 8 * y, mv),
        )
    )
    check(dut, busy=0, done=0)
    drive(
        dut,
        start=1,
        target_mb_x=x,
        target_mb_y=y,
        target_slot=slot,
        src_slot=n % 4,
        query_mvp_x=pred[0],
        query_mvp_y=pred[1],
        mv_lambda=weight,
    )
    slots = {k % 4: sources[k] for k in range(n, min(n + 2, W * H))}
    first = None
    fill = None
    addresses = window(x, y)
    requests = 0
    for t in range(1100):
        # A cache hit has fixed latency. Stall the source memory and the prediction slot independently.
        drive(
            dut,
            start=t == 0,
            limit_mv=limit_mv if t == 0 else not limit_mv,
            src_bundle_ready=t >= 15,
            next_bundle_ready=n % 3 != 1 and t >= 130,
            slot_free=n != 5 or t >= 780,
            mv_lambda_valid=n != 6 or t >= 525,
        )
        check(dut, fault=0)
        if abort and t == 375:
            drive(dut, ref_rd_data_valid=0)
            await registered_reset(dut)
            check(dut, done=0, fault=0)
            return
        if dut.done.value:
            assert first is not None and requests == 234 and not addresses.total() and fill == t - 65
            if n not in (5, 6):
                assert t == first + 656
            else:
                assert t > first + 656
            check(
                dut,
                selected_mv_x_qpel=mv[0] & 65535,
                selected_mv_y_qpel=mv[1] & 65535,
                selected_p16_y_sad=sad,
                left_searched_mv_x=mv[0] & 255,
                left_searched_mv_y=mv[1] & 63,
            )
            break
        if t:
            check(dut, busy=1)
        if dut.pred_fill_start.value:
            assert fill is None
            fill = t
        s = int(dut.current_rd_slot.value)
        index = 4 * int(dut.current_rd_row.value) + int(dut.current_rd_first.value) // 4
        word = slots[s][index] if s in slots else 0
        request = int(dut.ref_rd_valid.value)
        if request:
            if first is None:
                first = t
                if n and (n - 1) % 3 != 1:
                    assert t == 4
            assert t == first + requests
            requests += 1
            pos = sample(dut, "ref_rd_plane", "ref_rd_row", "ref_rd_col")
            assert addresses[pos] > 0
            addresses[pos] -= 1
            plane, row, col = pos
            addr = (0, 16, 20)[plane] * W * H + row * (W // 2 if plane else W) + col
        check(dut, ref_rd_last=request and requests == 234)
        await tick(dut)
        drive(
            dut,
            current_rd_data=word,
            ref_rd_data_valid=request,
            ref_rd_beat=cache[addr] if request else 0,
        )
    else:
        raise AssertionError("search timeout")
    for i, word in enumerate(expected):
        drive(dut, pred_rd_addr=128 * slot + i)
        await tick(dut)
        check(dut, done=0, fault=0, pred_rd_data=word)


@cocotb.test()
async def picture(dut: object) -> None:
    rng = np.random.default_rng(814)
    noise = rng.integers(256, size=(48, 64))
    pixels = sum(np.roll(noise, (a, b), (0, 1)) for a in range(3) for b in range(3)) // 9
    ref = Reference(pixels)
    cb, cr = rng.integers(256, size=(2, 24, 32))
    cache = [pack(row, 8) for plane in (pixels, cb, cr) for row in plane.reshape(-1, 16)]
    blocks = []
    for n in range(W * H):
        y, x = divmod(n, W)
        if x in (0, W - 1) and y in (0, H - 1):
            mv = (67 if not x else -67, 19 if not y else -19)
            block = ref.block(16 * x, 16 * y, mv)
        elif n % 2 or n == 4:
            block = ref.block(16 * x, 16 * y, (-9, 6))
        else:
            block = rng.integers(256, size=(16, 16))
        blocks.append(block)
    sources = [[pack(word, 8) for word in block.reshape(-1, 4)] for block in blocks]
    await clock(dut)
    await registered_reset(dut)
    for abort, refresh in ((True, 0), (False, 0), (False, 1)):
        rows = PictureRows(H, 0, refresh, H - 1).rows
        drive(dut, frame_start=1)
        await tick(dut)
        drive(dut, frame_start=0)
        await tick(dut)
        for n, source in enumerate(blocks):
            await job(dut, n, sources, cache, ref, cb, cr, source, rows[n // W].limit_mv, abort)
            if abort:
                break
