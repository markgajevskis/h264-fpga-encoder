# Copyright 2026 Mark Gajevskis
# SPDX-License-Identifier: Apache-2.0

from random import Random

import cocotb
import numpy as np
from bench import bits, check, drive, header, ready, reset, run, start, tick
from h264_model.bitstream import BitWriter
from h264_model.intra_decision import IntraChoice
from h264_model.macroblock import Component, Macroblock
from h264_model.macroblock_syntax import Slice
from h264_model.mode_decision import Decision


def test_mb_field_ser() -> None:
    run(__file__, RUN_W=16)


async def send(dut: object, rng: Random, fields: dict[str, int], prefix: str, body: str) -> None:
    drive(dut, start=1, **fields)
    await tick(dut)
    drive(dut, start=0)
    held = None
    for _ in range(100):
        check(dut, cw_valid=1, cw_mb=not prefix)
        n, word = int(dut.cw_length.value), int(dut.cw_value.value)
        assert 1 <= n <= 32
        if held:
            assert held == (n, word)
        assert f"{word:0{n}b}" == (prefix or body[:n])
        last = n == len(prefix + body)
        check(dut, cw_last=last)
        take = ready(rng)
        drive(dut, cw_ready=take)
        await tick(dut)
        held = None if take else (n, word)
        if take:
            if prefix:
                prefix = ""
            else:
                body = body[n:]
            if last:
                check(dut, cw_valid=0)
                return
    raise AssertionError("missing final field")


@cocotb.test()
async def fields(dut: object) -> None:
    rng = Random(21)
    await start(dut)
    drive(dut, start=1, run_present=1, run_value=65534, mb_present=1, cw_ready=0)
    await tick(dut)
    await reset(dut)
    check(dut, cw_valid=0)
    for kind in ("skip", "p16", "i4", "i16"):
        for pattern in range(48):
            is_p = kind in ("skip", "p16") or bool(pattern % 2)
            syntax = Slice(BitWriter(), is_p, 26, 1, 1)
            modes = [rng.randrange(9) for _ in range(16)] if pattern else [2] * 16
            choice = IntraChoice(modes, 0, pattern % 4, 0, rng.randrange(4)) if kind.startswith("i") else None
            mv = rng.choice([(134, -38), (-134, 38), (0, 0)]) if choice is None else None
            plane = Component(np.empty(0), [], [0] * 16 if kind == "i16" else [], [])
            mb = Macroblock(plane, plane, plane, choice, mv, pattern % 16, pattern // 16)
            decision = Decision(mb, skip=kind == "skip")
            inputs, body = header(decision, syntax, 0, 0, rng.choice([-26, 25, 0, 1]))
            count = rng.choice([0, 1, 127, 65534, rng.randrange(65535)])
            writer = BitWriter()
            if is_p:
                writer.ue(count)
            inputs.update(run_value=count, run_present=is_p, slice_is_p=is_p, mb_present=not decision.skip)
            await send(dut, rng, inputs, bits(writer), body)
