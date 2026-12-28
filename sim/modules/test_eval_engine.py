# Copyright 2026 Mark Gajevskis
# SPDX-License-Identifier: Apache-2.0

import cocotb
import numpy as np
from bench import check, drive, load_words, pack, reset, run, start, tick, unsigned
from cocotb.triggers import Timer
from h264_model.intra_decision import RING_X, RING_Y, Position, choose
from h264_model.intra_prediction import selected4


def test_eval_engine() -> None:
    run(__file__, "eval_lanes", "ring_builder")


async def load(dut: object, pos: Position) -> None:
    for plane in range(3):
        edges = pos.edges(plane, True)
        size = 8 if plane else 16
        await load_words(dut, 5 + 2 * plane, edges.top[:size])
        await load_words(dut, 6 + 2 * plane, edges.left)
        if plane:
            await load_words(dut, 10 + plane, pos.block(plane).ravel())
    front = pos.edges(0, True)
    tail = pos.edges(0, False)
    await load_words(dut, 0, pos.block(0).ravel(), pos.decoded[0][pos.region(0)].ravel())
    await load_words(dut, 2, front.top[:16])
    await load_words(dut, 3, front.top[16:])
    await load_words(dut, 4, front.left)
    drive(
        dut,
        top_av=front.above,
        top_right_av=front.above,
        left_av=front.beside,
        corner_av=front.above and front.beside,
        corner_px=front.corner,
        i16_top_av=front.above,
        i16_left_av=front.beside,
        tail_top=pack(tail.top[:16], 8),
        tail_top_right=pack(tail.top[16:], 8),
        tail_left=pack(tail.left, 8),
    )


def rebuild(pos: Position, blk: int, mode: int) -> np.ndarray:
    edges = pos.edges(0, False)
    samples = edges.surround(pos.decoded[0][pos.region(0)])
    ring = samples[RING_Y[blk], RING_X[blk]]
    return selected4(ring, mode, True, True)


async def evaluate(dut: object, pos: Position, tag: int, overlap: bool) -> None:
    choice = choose(pos)
    await load(dut, pos)
    drive(dut, mb_eval_start=1, mb_tag=tag)
    await tick(dut)
    drive(dut, mb_eval_start=0)
    # A rebuild on the first free clock borrows four row slots from I16.
    accepted = [24 + 16 * k + (4 if k and overlap else 0) for k in range(16)]
    results = {cycle + 21: k for k, cycle in enumerate(accepted)}
    last = accepted[-1]
    index = 0
    for cycle in range(1, last + 59):
        regen = overlap and 32 <= cycle <= 37
        request = index < 16 and (not index or cycle > accepted[index - 1] + 1)
        drive(
            dut,
            regen_start=regen,
            regen_mode=6,
            preview_mode=not regen,
            start=request,
            blk=0 if regen else index % 16,
        )
        await Timer(1, unit="ns")
        check(
            dut,
            start_accepted=cycle in accepted,
            regen_accepted=overlap and cycle == 37,
            done=cycle in results,
            mb_eval_done=cycle == last + 57,
            regen_valid=overlap and 41 <= cycle <= 44,
        )
        if cycle in accepted:
            index += 1
        if overlap and 41 <= cycle <= 44:
            assert unsigned(dut.regen_px) == rebuild(pos, 0, 6)[cycle - 41].tolist()
        if cycle in results:
            block = results[cycle]
            check(dut, done_blk=block, best_mode_q=choice.modes[block])
        if cycle in (last + 25, last + 57):
            check(dut, i16_best_q=choice.mode16, i16_best_sad=choice.sad16, inxn_preview_sum_q=choice.sad4)
        if cycle == last + 57:
            check(dut, chroma_best_q=choice.chroma)
        await tick(dut)
    assert index == 16


async def rebuilds(dut: object, pos: Position) -> None:
    for blk in range(16):
        for mode in range(9):
            expected = rebuild(pos, blk, mode)
            drive(dut, regen_start=1, preview_mode=0, regen_mode=mode, blk=blk)
            await Timer(1, unit="ns")
            check(dut, regen_accepted=1)
            for cycle in range(1, 8):
                await tick(dut)
                drive(dut, regen_start=0)
                check(dut, regen_valid=cycle >= 4)
                if 3 <= cycle <= 6:
                    check(dut, regen_row_next=cycle - 3)
                if cycle >= 4:
                    assert unsigned(dut.regen_px) == expected[cycle - 4].tolist()
    await tick(dut)
    check(dut, regen_valid=0)


@cocotb.test()
async def modes_and_rows(dut: object) -> None:
    rng = np.random.default_rng(59)
    await start(dut)
    drive(dut, mb_eval_start=1)
    await tick(dut)
    drive(dut, mb_eval_start=0)
    for _ in range(12):
        await tick(dut)
    await reset(dut)
    check(dut, done=0, mb_eval_done=0, regen_valid=0)
    for case in range(20):
        planes = [rng.integers(256, size=(2 * n, 3 * n)) for n in (16, 8, 8) * 2]
        if case in (3, 7):
            for plane in planes:
                plane.fill(0 if case == 3 else 255)
        # Distinguish the two chroma banks. Swapping the planes makes horizontal win.
        if case == 15:
            for plane, value in [(1, 0), (2, 255)]:
                planes[plane][8:, 8:16] = value
                planes[plane][8:, 7] = 255 - value
                planes[plane + 3][7, 8:16] = value
        # A horizontal Cb ramp separates the left edge from its DC means.
        if case in (12, 13):
            planes[1][:8, 7] = 0 if case == 12 else np.arange(8) * 32
            planes[1][:8, 8:16] = planes[1][:8, 7:8]
            planes[2].fill(128)
        pos = Position(tuple(planes[:3]), tuple(planes[3:]), case % 2, case // 2 % 2)
        await evaluate(dut, pos, case % 2, case == 11)
    await rebuilds(dut, pos)
