# Copyright 2026 Mark Gajevskis
# SPDX-License-Identifier: Apache-2.0

from random import Random

import cocotb
import numpy as np
from bench import bits, check, drive, header, pack, ready, reset, run, start, tick
from h264_model.bitstream import BitWriter
from h264_model.intra_decision import IntraChoice
from h264_model.macroblock import Component, Macroblock
from h264_model.macroblock_syntax import Slice
from h264_model.mode_decision import Decision
from h264_model.scan import scan


def test_mb_entropy_coder() -> None:
    run(
        __file__,
        "block_mapping_pkg",
        "mb_field_ser",
        "cavlc_block_gen",
        "cavlc_merge64",
        "coeff_token_lut",
        "total_zeros_lut",
        "run_before_lut",
        W_MBS=4,
        H_MBS=3,
    )


def make_block(rng: Random, kind: str) -> tuple[Decision, list[int]]:
    bank = [0] * 400
    if kind != "s":
        for i in rng.sample(range(400), rng.choice([8, 72, 152, 400])):
            bank[i] = rng.choice([-500, -2, -1, 1, 2, 500])
    data = np.array(bank)
    dc = scan(data[376:392])[0] if kind == "i" else []
    luma = Component.from_levels(np.zeros((16, 16)), data[:256], dc)
    planes = []
    for ac, dc_base in [(256, 392), (316, 396)]:
        levels = np.pad(data[ac : ac + 60].reshape(4, 15), ((0, 0), (1, 0)))
        planes.append(Component.from_levels(np.zeros((8, 8)), levels, bank[dc_base : dc_base + 4]))
    intra = None
    if kind in "ix":
        intra = IntraChoice([rng.randrange(9) for _ in range(16)], 0, rng.randrange(4), 0, rng.randrange(4))
    mv = None if intra else rng.choice([(-134, 38), (134, -38), (0, 0)])
    return Decision(Macroblock.assemble(luma, *planes, intra, mv), skip=kind == "s"), bank


def request(
    syntax: Slice, decision: Decision, index: int, last: bool, delta: int
) -> tuple[dict[str, int], str, int, int]:
    y, x = divmod(index, 4)
    fields, prefix = header(decision, syntax, x, y, delta)
    mb = decision.mb
    top = []
    for grid, n in zip(syntax.counts, (4, 2, 2), strict=True):
        top.extend(grid[y * n - 1][x * n : (x + 1) * n])
    blocks = [mb.luma.dc, *mb.luma.blocks, mb.cb.dc, mb.cr.dc, *mb.cb.blocks, *mb.cr.blocks]
    fields.update(
        mb_is_skip=decision.skip,
        frame_is_p=syntax.is_p,
        slice_last=last,
        mb_x=x,
        slice_first_row=y == 0,
        tc_per_block=pack([len(b) - b.count(0) for b in blocks], 5),
        top_tc_snapshot=pack(top if y else [15] * 8, 5),
        inxn_chosen_spec=fields.pop("chosen_modes"),
        inxn_pred_spec=fields.pop("pred_modes"),
        mvd_l0_x=fields.pop("mvd_x"),
        mvd_l0_y=fields.pop("mvd_y"),
    )
    offset = syntax.bw.length
    size = syntax.write(decision, x, y, (syntax.qp + delta) % 52)
    if last and syntax.skipped:
        syntax.bw.ue(syntax.skipped)
    return fields, bits(syntax.bw)[offset:], len(prefix), size - len(prefix)


async def transfer(dut: object, rng: Random, bank: list[int], expected: str) -> None:
    drive(dut, start=1)
    await tick(dut)
    drive(dut, start=0)
    held = None
    for cycle in range(1, 5000):
        if not expected and cycle == 1:
            check(dut, mb_done=0)
        if dut.mb_done.value:
            assert not expected
            check(dut, wr_valid=0)
            return
        stall = not ready(rng) or 10 <= cycle < 110
        drive(dut, wr_stall=stall)
        if held:
            check(dut, wr_valid=1, wr_n=held[0], wr_data=held[1])
        if dut.wr_valid.value:
            n, data = int(dut.wr_n.value), int(dut.wr_data.value)
            assert n == min(8, len(expected)) and n > 0
            assert expected[:n] == f"{data:0{n}b}"
            held = (n, data) if stall else None
            if not stall:
                expected = expected[n:]
        level = bank[int(dut.qlevel_b_index.value)]
        await tick(dut)
        drive(dut, qlevel_b_rdata=level)
        if cycle == 1 and not expected:
            check(dut, mb_done=1)
    raise AssertionError("macroblock did not finish")


@cocotb.test()
async def slices(dut: object) -> None:
    rng = Random(46)
    await start(dut)
    pictures = (
        ("i",),
        ("ixxiixxiixxi",),
        ("sspxisspxpss",),
        ("s" * 12,),
        ("ixxi", "xiixixxi"),
        ("ppss", "sspxisss"),
        ("ssss", "psss", "sssp"),
    )
    for slices_in_picture in pictures:
        is_p = any("s" in kinds or "p" in kinds for kinds in slices_in_picture)
        qp = 26
        drive(dut, frame_start=1, start=0, wr_stall=0)
        await tick(dut)
        drive(dut, frame_start=0)
        for kinds in slices_in_picture:
            # Reset interrupts the first picture during its first macroblock.
            height = 3 if len(kinds) == 1 else len(kinds) // 4
            syntax = Slice(BitWriter(), is_p, qp, 4, height)
            for index, kind in enumerate(kinds):
                decision, bank = make_block(rng, kind)
                delta = rng.choice([-26, 25, 0, -3])
                fields, expected, header_bits, texture = request(
                    syntax, decision, index, index == 4 * height - 1, delta
                )
                drive(dut, **fields)
                if len(kinds) == 1:
                    drive(dut, start=1, wr_stall=1)
                    await tick(dut)
                    drive(dut, start=0)
                    for _ in range(10):
                        await tick(dut)
                    await reset(dut)
                    check(dut, mb_done=0, wr_valid=0)
                else:
                    await transfer(dut, rng, bank, expected)
                    check(dut, metric_header_bits=header_bits, metric_texture_bits=texture)
            qp = syntax.qp
        await tick(dut)
        check(dut, mb_done=0, wr_valid=0)
