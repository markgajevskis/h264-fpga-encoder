# Copyright 2026 Mark Gajevskis
# SPDX-License-Identifier: Apache-2.0

from random import Random

import cocotb
import numpy as np
from bench import check, drive, lanes, pack, ready, reset, run, signed, start, tick
from h264_model.macroblock import _component
from h264_model.quantisation import chroma_qp, quantise, rescale
from h264_model.scan import CHROMA, LUMA, ZIGZAG
from h264_model.transform import forward, inverse

VISIT = [0, 1, 2, 4, 3, 5, 8, 6, 9, 7, 10, 12, 11, 13, 14, 15]


def test_resid_stream() -> None:
    run(__file__, "block_mapping_pkg", "quant_tables_pkg", "xform_rc", "quant_lanes")


def reference(kind: int, qp: int, qpc: int, src: np.ndarray, pred: np.ndarray) -> tuple[dict, np.ndarray]:
    """Convert model scans to the level bank's raster order."""
    bank = {}
    pixels = np.empty_like(src)
    for base, order in [(0, LUMA), (16, CHROMA), (20, CHROMA)]:
        n = 2 if base else 4
        if not base and kind == 1:
            levels = quantise(forward(src[:16] - pred[:16]), qp, True)
            pixels[:16] = (inverse(rescale(levels, qp)) + pred[:16]).clip(0, 255)
            for k, (i, j) in enumerate(order):
                for pos, value in enumerate(levels[k].flat):
                    bank[16 * (4 * i + j) + pos] = value
            continue
        planes = []
        for samples in (src, pred):
            plane = np.empty((n * 4, n * 4), dtype=int)
            for k, (i, j) in enumerate(order):
                plane[i * 4 : i * 4 + 4, j * 4 : j * 4 + 4] = samples[base + k]
            planes.append(plane)
        comp = _component(*planes, qpc if base else qp, kind != 2)
        for k, (i, j) in enumerate(order):
            pixels[base + k] = comp.decoded[i * 4 : i * 4 + 4, j * 4 : j * 4 + 4]
            raster = np.zeros(16, dtype=int)
            raster[ZIGZAG[int(bool(comp.dc)) :]] = comp.blocks[k]
            addr = 256 + 15 * (base + k - 16) if base else 16 * (4 * i + j)
            for pos, value in enumerate(raster[int(bool(base)) :]):
                bank[addr + pos] = value
        for pos, value in enumerate(comp.dc):
            bank[376 + (base + pos if base else ZIGZAG[pos])] = value
    return bank, pixels


async def macroblock(
    dut: object, rng: Random, kind: int, qp: int, stall: bool, abort: bool = False, drop: int = 0,
    offset: int = 0,
) -> None:
    src, pred = np.random.default_rng(rng.getrandbits(32)).integers(256, size=(2, 24, 4, 4))
    src[0], pred[0] = 255, 0
    src[1], pred[1] = 0, 255
    if qp == 51:
        src[2] = pred[2]
    qpc = chroma_qp(qp, offset)
    if qpc == 4:
        src[16:20], pred[16:20] = 255, 0
        src[20:], pred[20:] = 0, 255
    expected, pixels = reference(kind, qp, qpc, src, pred)
    if qpc == 4:
        assert (expected[392], expected[396]) == (2040, -2040)
    # Level writes stay intact. A masked quadrant reconstructs the prediction.
    if kind == 2:
        for b in range(16):
            if drop & (1 << (b // 4)):
                pixels[b] = pred[b]
    drive(
        dut,
        mb_start=1,
        drop_luma=0,
        mb_class=kind,
        qp_y=qp,
        qp_c=qpc,
        row_valid=0,
        eval_regen_accepted=0,
        recon_ready=kind == 1 or not stall,
    )
    await tick(dut)
    drive(dut, mb_start=0)
    order = (VISIT if kind == 1 else list(range(16))) + list(range(16, 24))
    inverse_order = list(range(16 if kind == 1 else 0, 24))
    reads = [(b, r) for b in inverse_order for r in range(4)]
    bank = {}
    rows, levels, recon = {}, {}, {}
    regen = VISIT.copy() if kind == 1 else []
    waiting = False
    due = 0
    delay = 0
    dc = [(2, 0)] * 4 if kind == 0 else []
    dc += [(3, 0), (3, 1)]
    for cycle in range(1, 900):
        if cycle == 170:
            drive(dut, drop_luma=drop)
        if abort and cycle == 70:
            await reset(dut)
            check(dut, recon_valid=0, lvl_valid=0, fwd_req=0)
            return
        if stall and kind != 1 and cycle == 250:
            drive(dut, recon_ready=1)
            delay = 250 - (224 if kind == 0 else 206)
        take = False
        if waiting:
            check(dut, i4_req=1)
        if dut.i4_req.value:
            check(dut, fwd_blk=regen[0])
            take = not stall or ready(rng)
            waiting = not take
            if take:
                due = cycle + 3
                regen.pop(0)
            else:
                delay += 1
        drive(dut, eval_regen_accepted=take)
        if due:
            check(dut, fwd_req=cycle == due)
        if dut.fwd_req.value:
            b = order.pop(0)
            check(dut, fwd_blk=b)
            i4 = kind == 1 and b < 16
            if i4:
                assert cycle == due
                due = 0
            for r in range(4):
                rows[cycle + 1 + r] = b, r
                levels[cycle + 12 + r] = int(i4), b
                if i4:
                    recon[cycle + 23 + r] = b, r
        drive(dut, row_valid=cycle in rows)
        if cycle in rows:
            b, r = rows.pop(cycle)
            drive(dut, src_row=pack(src[b, r], 8), pred_row=pack(pred[b, r], 8))
        check(dut, ql_we=int(dut.lvl_valid.value))
        if cycle in levels:
            check(dut, lvl_valid=1)
        if dut.lvl_valid.value:
            tag, b = levels.pop(cycle) if cycle in levels else dc.pop(0)
            check(dut, lvl_kind=tag, lvl_blk=b)
        addresses = [4 * int(dut.ql_row[i].value) + i for i in range(4)]
        if dut.ql_we.value:
            for i, value in enumerate(signed(dut.ql_wdata)):
                if int(dut.ql_lane_we.value) & (1 << i):
                    addr = addresses[i]
                    assert addr not in bank
                    assert value == expected[addr], (addr, value, expected[addr])
                    bank[addr] = value
        if dut.ql_rd.value:
            recon[cycle + 12] = reads.pop(0)
        check(dut, recon_valid=cycle in recon)
        if cycle in recon:
            b, r = recon.pop(cycle)
            check(dut, recon_blk=b, recon_row=r, recon_pixels=pack(pixels[b, r], 8))
        if cycle == (426, 633, 408)[kind] + delay:
            assert not any([rows, levels, recon, reads, order, regen, dc])
            assert bank == expected
            return
        await tick(dut)
        lanes(dut.ql_rdata, [bank.get(addr, 0) for addr in addresses])
    raise AssertionError("macroblock timeout")


@cocotb.test()
async def levels_and_samples(dut: object) -> None:
    await start(dut)
    rng = Random(31)
    await macroblock(dut, rng, 0, 30, False, abort=True)
    for kind in range(3):
        for qp in (10, 51, rng.randrange(11, 51)):
            await macroblock(dut, rng, kind, qp, qp == 51)
    for mask in (1, 2, 4, 8, 5, 10, 15):
        await macroblock(dut, rng, 2, 30, mask == 15, drop=mask)
    await macroblock(dut, rng, 0, 26, False, drop=15)

    for kind in range(3):
        for qp, offset in ((16, -12), (51, 12), (29, 6), (10, -5), (10, -4), (10, -3), (10, -2), (10, -1)):
            await macroblock(dut, rng, kind, qp, False, offset=offset)
