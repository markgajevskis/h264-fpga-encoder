# Copyright 2026 Mark Gajevskis
# SPDX-License-Identifier: Apache-2.0

from random import Random

import cocotb
from bench import bits, check, drive, ready, reset, run, start, tick
from h264_model.bitstream import BitWriter
from h264_model.cavlc import write_block


def test_cavlc_block_gen() -> None:
    run(__file__, "coeff_token_lut", "total_zeros_lut", "run_before_lut")


def blocks(rng: Random) -> list[list[int]]:
    cases = [
        [2] * 16,
        [0] * 16,
        [0, -1, 0, 1],
        [1] + [0] * 14 + [-1],
        [2] * 10 + [0] * 5,
        [2064, -2064, 1, -1] + [0] * 11,
    ]
    for _ in range(120):
        n = rng.choice([4, 15, 16])
        levels = [0] * n
        for pos in rng.sample(range(n), rng.randrange(n + 1)):
            levels[pos] = rng.choice([-2000, -32, -4, -2, -1, 1, 2, 9, 17, 2000])
        cases.append(levels)
    return cases


@cocotb.test()
async def overlapping_blocks(dut: object) -> None:
    rng = Random(82)
    await start(dut)
    drive(dut, start=1, n_coeff=16, nc_sel=0, is_chroma_dc=0, cw_ready=0)
    await tick(dut)
    drive(dut, start=0, level_valid=1, level_pos=0, level=1)
    await tick(dut)
    await reset(dut)
    check(dut, start_ready=1, cw_valid=0, done=0)
    cases = blocks(rng)
    send = received = 0
    pos = -1
    expected = []
    held = None
    finished = False
    first = None
    for cycle in range(10000):
        check(dut, done=finished)
        finished = False
        accept = cycle < 40 or ready(rng)
        drive(dut, start=0, level_valid=0, cw_ready=accept)
        if send < len(cases):
            levels = cases[send]
            if pos == -1:
                sel = 4 if len(levels) == 4 else send % 4
                drive(dut, start=1, n_coeff=len(levels), nc_sel=sel, is_chroma_dc=sel == 4)
                if dut.start_ready.value:
                    writer = BitWriter()
                    write_block(writer, levels, [0, 2, 4, 8, -1][sel])
                    expected.append(bits(writer))
                    pos = 0
            elif send == 0 or ready(rng):
                check(dut, level_ready=1)
                drive(dut, level_valid=1, level_pos=pos, level=levels[pos])
                pos += 1
                if pos == len(levels):
                    if send == 0:
                        first = cycle + 3
                    send += 1
                    pos = -1

        if received == 0:
            check(dut, cw_valid=first is not None and cycle >= first)
        if held:
            check(dut, cw_valid=1, cw_length=held[0], cw_value=held[1])
        if dut.cw_valid.value:
            n, word = int(dut.cw_length.value), int(dut.cw_value.value)
            assert 1 <= n <= 32
            assert expected[received][:n] == f"{word:0{n}b}"
            held = None if accept else (n, word)
            if accept:
                expected[received] = expected[received][n:]
                if not expected[received]:
                    finished = True
                    received += 1
        await tick(dut)
        if received == len(cases):
            check(dut, done=1, cw_valid=0)
            await tick(dut)
            check(dut, done=0, cw_valid=0)
            return
    raise AssertionError((send, received))
