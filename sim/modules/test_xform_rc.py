# Copyright 2026 Mark Gajevskis
# SPDX-License-Identifier: Apache-2.0

from random import Random

import cocotb
import numpy as np
from bench import check, drive, lanes, reset, run, signed, start, tick
from h264_model import transform


def test_xform_rc() -> None:
    run(__file__)


def vector(mode: int, post: int, block: np.ndarray) -> tuple[list, list]:
    if len(block) == 2:
        # Chroma stores the four DC samples in lanes 0, 3, 1, 2.
        source = block.ravel()
        result = transform.hadamard(block).ravel()
        if mode == 2:
            source = source[[0, 2, 3, 1]]
        else:
            result = result[[0, 2, 3, 1]]
        return [source.tolist()], [result.tolist()]
    if mode == 1 and post == 2:
        return block.tolist(), transform.inverse(block).tolist()
    if mode == 1:
        rows = transform._butterfly(block.T).T
        raw = transform._butterfly(rows)
    else:
        raw = transform.forward(block) if mode == 0 else transform.hadamard(block)
    shift = (0, 1, 6)[post]
    return block.tolist(), ((raw + (1 << shift) // 2) >> shift).tolist()


@cocotb.test()
async def pipeline(dut: object) -> None:
    rng = Random(53)
    await start(dut)
    drive(dut, in_valid=1, in_single=0, in_mode=0)
    for _ in range(4):
        await tick(dut)
    drive(dut, in_valid=0)
    await tick(dut)
    check(dut, pre_valid=1)
    await reset(dut)
    check(dut, out_valid=0, pre_valid=0)
    expected = {}
    cycle = 0

    async def advance() -> None:
        nonlocal cycle
        await tick(dut)
        cycle += 1
        check(dut, pre_valid=cycle + 1 in expected, out_valid=cycle in expected)
        if cycle + 1 in expected:
            tag, index, _ = expected[cycle + 1]
            check(dut, pre_idx=index, pre_tag=tag)
        if cycle in expected:
            tag, index, row = expected.pop(cycle)
            check(dut, out_idx=index, out_tag=tag)
            assert signed(dut.out_row) == row

    for tag in range(256):
        single = tag % 8 in (6, 7)
        mode = tag % 4
        post = 0 if single else tag % 3
        size = 2 if single else 4
        block = np.array([rng.randint(-2048, 2047) for _ in range(size**2)]).reshape(size, size)
        if tag < 16:
            block.fill(0)
            block[0, 0] = (-131072 if tag < 8 else 131071) if mode else 255
        inputs, outputs = vector(mode, post, block)
        for i, row in enumerate(inputs):
            if i and tag % 2:
                drive(dut, in_valid=0)
                for _ in range(rng.randrange(3)):
                    await advance()
            drive(
                dut,
                in_valid=1,
                in_single=single,
                in_mode=mode,
                in_post=post if not i else 0,
                in_tag=tag if not i else 0,
            )
            lanes(dut.in_row, row)
            if i == len(inputs) - 1:
                for j, values in enumerate(outputs):
                    expected[cycle + 3 + j] = tag, j, values
            await advance()
        drive(dut, in_valid=0)
        for _ in inputs:
            await advance()
    for _ in range(4):
        await advance()
    assert not expected
