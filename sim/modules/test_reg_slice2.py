# Copyright 2026 Mark Gajevskis
# SPDX-License-Identifier: Apache-2.0

from collections import deque
from random import Random

import cocotb
from bench import check, drive, ready, reset, run, start, tick
from cocotb.triggers import Timer


def test_reg_slice2() -> None:
    run(__file__)


@cocotb.test()
async def two_words(dut: object) -> None:
    rng = Random(76)
    await start(dut)
    for abort in (True, False):
        words = deque([0, 2**32 - 1, *[rng.getrandbits(32) for _ in range(500)]])
        queue = deque()
        valid = False
        for t in range(1500):
            valid = bool(words) and (valid or t < 20 or ready(rng))
            take = t >= 5 and (t < 20 or ready(rng))
            drive(dut, s_valid=valid, s_data=words[0] if words else 0, m_ready=take)
            await Timer(1, unit="ns")
            space = len(queue) < 2
            check(dut, s_ready=space, m_valid=bool(queue))
            if queue:
                check(dut, m_data=queue[0])
            if abort and t == 4:
                await reset(dut)
                check(dut, m_valid=0)
                break
            if queue and take:
                queue.popleft()
            if valid and space:
                queue.append(words.popleft())
                valid = False
            await tick(dut)
            if not words and not queue:
                check(dut, m_valid=0)
                break
        else:
            raise AssertionError("slice timeout")
