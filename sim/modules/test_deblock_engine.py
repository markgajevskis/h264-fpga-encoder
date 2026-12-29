# Copyright 2026 Mark Gajevskis
# SPDX-License-Identifier: Apache-2.0

from random import Random

import cocotb
import numpy as np
from bench import block_words, check, drive, pack, ready, reset, run, start, tick
from cocotb.triggers import Timer
from h264_model.deblocking import FilterData, deblock
from h264_model.rows import Row

W, H = 4, 3


def test_deblock_engine() -> None:
    run(
        __file__,
        "block_mapping_pkg",
        "chroma_qp_pkg",
        "deblock_stream",
        "deblock_filter_ctrl",
        "deblock_edge_pipe",
        W_MBS=W,
        H_MBS=H,
    )


def picture(rng: Random, rows: list[Row], offset: int) -> tuple[list, dict]:
    samples = np.random.default_rng(rng.getrandbits(32))
    planes = tuple(samples.integers(118, 138, size=(s * H, s * W)) for s in (16, 8, 8))
    planes[0][0, :2] = [0, 255]
    qp = samples.integers(32, 52, size=(H, W)).tolist()
    qp[0][:2] = [0, 51]
    vectors = [[rng.choice([None, (0, 0), (-67, 19), (67, -19), (4, 0)]) for _ in range(W)] for _ in range(H)]
    vectors[0] = [None, (0, 0), (3, 0), (7, 0)]
    counts = samples.integers(2, size=(4 * H, 4 * W))
    counts[:4, 4:] = 0
    inputs = []
    for y in range(H):
        for x in range(W):
            words = block_words(
                tuple(
                    p[s * y : s * y + s, s * x : s * x + s] for p, s in zip(planes, (16, 8, 8), strict=True)
                )
            )
            tags = list(range(24))
            rng.shuffle(tags)
            for tag in tags:
                for r in range(4):
                    pixels = int.from_bytes(words[tag * 4 + r].to_bytes(4, "little"), "big")
                    inputs.append({"recon_tag": tag, "recon_row": r, "recon_pixels": pixels})
            mv = vectors[y][x]
            vx, vy = mv or (0, 0)
            nz = counts[4 * y : 4 * y + 4, 4 * x : 4 * x + 4]
            inputs.append(
                {
                    "recon_mb_x": x,
                    "recon_mb_y": y,
                    "recon_unfiltered_top": rows[y].unfiltered_top,
                    "recon_effective_qpy": qp[y][x],
                    "recon_inter": mv is not None,
                    "recon_mv_l0_x": vx,
                    "recon_mv_l0_y": vy,
                    "recon_luma_nz_4x4": pack(nz.ravel(), 1),
                }
            )
    deblock(planes, FilterData(qp, vectors, counts.tolist(), offset), rows)
    expected = {(i, x, y): v for i, p in enumerate(planes) for (y, x), v in np.ndenumerate(p)}
    return inputs, expected


@cocotb.test()
async def filtered_picture(dut: object) -> None:
    rng = Random(87)
    await start(dut)
    cases = [(rows, 0) for rows in ((), (), (1,), (1, 2), (0,), (2,), ())]
    cases.extend(((2,), offset) for offset in range(-12, 13) if offset)
    for index, (bypass, offset) in enumerate(cases):
        abort = index == 0
        rows = [Row(unfiltered_top=y in bypass) for y in range(H)]
        drive(dut, frame_start=1, chroma_qp_offset=offset, recon_valid=0, recon_mb_done=0)
        await tick(dut)
        drive(dut, frame_start=0)
        inputs, expected = picture(rng, rows, offset)
        held = None
        waiting = False
        pos = 0
        for t in range(30000):
            if abort and t == 610:
                drive(dut, recon_valid=0, recon_mb_done=0)
                await reset(dut)
                check(dut, final_valid=0, frame_done=0, fault=0)
                break
            take = t % 211 >= 29 and ready(rng)
            item = inputs[pos] if pos < len(inputs) and (waiting or ready(rng)) else {}
            done = "recon_mb_x" in item
            drive(dut, final_ready=take, recon_valid=bool(item) and not done, recon_mb_done=done, **item)
            await Timer(1, unit="ns")
            check(dut, fault=0, frame_done=0)
            waiting = bool(item) and not done and not dut.recon_ready.value
            if item and not waiting:
                pos += 1
            last = False
            if held:
                check(dut, final_valid=1)
            if dut.final_valid.value:
                result = tuple(
                    int(getattr(dut, "final_" + key).value)
                    for key in ("plane", "x", "y", "pixels", "keep", "frame_last")
                )
                assert held is None or held == result
                held = None if take else result
                if take:
                    plane, x, y, data, keep, last = result
                    assert keep in (12, 15)
                    for i, value in enumerate(data.to_bytes(4, "big")[: keep.bit_count()]):
                        assert expected.pop((plane, x + i, y)) == value, (plane, x + i, y)
                    assert bool(last) == (not expected)
            await tick(dut)
            if last:
                assert not abort and pos == len(inputs) and not expected
                check(dut, frame_done=1, fault=0, final_valid=0)
                await tick(dut)
                check(dut, frame_done=0, final_valid=0)
                break
        else:
            raise AssertionError("deblocking timeout")
