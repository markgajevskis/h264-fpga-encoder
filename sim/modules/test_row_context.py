# Copyright 2026 Mark Gajevskis
# SPDX-License-Identifier: Apache-2.0

from random import Random

import cocotb
from bench import check, clock, drive, run, tick

WIDTH = 80


def test_row_context() -> None:
    run(__file__, W_MBS=WIDTH)


@cocotb.test()
async def read_before_write(dut: object) -> None:
    await clock(dut)
    rng = Random(53)
    memories = {"edge_y": [None] * (4 * WIDTH), "edge_c": [None] * (4 * WIDTH), "ncm": [None] * (10 * WIDTH)}
    depth = 10 * WIDTH
    for cycle in range(4 * depth):
        expected = {}
        for name, memory in memories.items():
            n = len(memory)
            width = 8 if name == "ncm" else 32
            if cycle < depth:
                write = read = cycle % n
                enable = True
                value = rng.getrandbits(width) if write else 0
            elif cycle < 3 * depth:
                write = rng.randrange(n)
                read = write if cycle % 2 else rng.randrange(n)
                enable = rng.randrange(3) != 0
                value = rng.getrandbits(width) if cycle % 8 else (1 << width) - 1
            else:
                write, read = n - 1, cycle % n
                enable, value = False, 0
            drive(
                dut,
                **{
                    name + "_we": enable,
                    name + "_waddr": write,
                    name + "_wdata": value,
                    name + "_raddr": read,
                },
            )
            if memory[read] is not None:
                expected[name + "_rdata"] = memory[read]
            if enable:
                memory[write] = value
        await tick(dut)
        check(dut, **expected)
    assert all(None not in memory for memory in memories.values())
