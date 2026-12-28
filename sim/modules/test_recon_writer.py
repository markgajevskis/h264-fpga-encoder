# Copyright 2026 Mark Gajevskis
# SPDX-License-Identifier: Apache-2.0

from collections import deque
from random import Random

import cocotb
from bench import check, drive, ready, reset, run, sample, start, tick
from cocotb.triggers import Timer

W, H = 64, 48
BASE = (0, 0x200000)


def test_recon_writer() -> None:
    run(__file__, W=W, H=H)


def samples(rng: Random) -> tuple[bytes, deque]:
    picture = bytes([0, 255]) + rng.randbytes(W * H * 3 // 2 - 2)
    items = []
    pos = 0
    for p, s in enumerate((1, 2, 2)):
        for y in range(H // s):
            for x in range(0, W // s, 4):
                word = picture[pos : pos + 4]
                if p and not ready(rng) and pos + 4 < len(picture):
                    for i in (0, 2):
                        items.append((p, x + i, y, int.from_bytes(word[i : i + 2], "big") << 16, 12))
                else:
                    items.append((p, x, y, int.from_bytes(word, "big"), 15))
                pos += 4
    last = items.pop()
    if ready(rng):
        rng.shuffle(items)
    items.append(last)
    return picture, deque(items)


async def frame(dut: object, rng: Random, n: int, abort: bool = False) -> None:
    picture, items = samples(rng)
    base = BASE[n % 2]
    missing = dict(enumerate(picture, base))
    drive(dut, frame_start=1, final_valid=0, m_wresp_valid=0)
    await tick(dut)
    drive(dut, frame_start=0)
    pending = deque()
    held_cmd = held_data = addr = None
    waiting = False
    for t in range(12000):
        if abort and t == 98:
            drive(dut, final_valid=0, m_wresp_valid=0)
            await reset(dut)
            check(dut, commit_pulse=0, fault=0, reference_valid=0, commit_count=0)
            return
        send = bool(items) and (waiting or ready(rng))
        if send:
            p, x, y, value, keep = items[0]
            drive(
                dut,
                final_plane=p,
                final_x=x,
                final_y=y,
                final_pixels=value,
                final_keep=keep,
                final_frame_last=len(items) == 1,
            )
        cmd = t > 75 and ready(rng)
        data = ready(rng)
        resp = bool(pending and pending[0] <= t and ready(rng))
        drive(dut, final_valid=send, m_cmd_ready=cmd, m_wdata_ready=data, m_wresp_valid=resp)
        await Timer(1, unit="ns")
        check(dut, fault=0, m_rdata_ready=0)
        if dut.commit_pulse.value:
            assert not items and not missing and not pending and addr is None
            check(dut, commit_count=n + 1, reference_valid=1, ref_base=base, m_cmd_valid=0, m_wdata_valid=0)
            await tick(dut)
            check(dut, commit_pulse=0)
            return
        check(dut, commit_count=n, reference_valid=n != 0)
        if resp:
            pending.popleft()
        waiting = send and not dut.final_ready.value
        if send and not waiting:
            items.popleft()
        if held_cmd is not None:
            check(dut, m_cmd_valid=1, m_cmd_addr=held_cmd)
        if dut.m_cmd_valid.value:
            check(dut, m_cmd_we=1, m_cmd_len=0)
            assert addr is None
            a = int(dut.m_cmd_addr.value)
            assert a % 16 == 0 and base <= a < base + len(picture)
            held_cmd = None if cmd else a
            if cmd:
                addr = a
        if held_data:
            check(dut, m_wdata_valid=1, m_wdata=held_data[0], m_wstrb=held_data[1])
        if dut.m_wdata_valid.value:
            check(dut, m_wlast=1)
            word, mask = sample(dut, "m_wdata", "m_wstrb")
            assert addr is not None and mask
            held_data = None if data else (word, mask)
            if data:
                for i, byte in enumerate(word.to_bytes(16, "little")):
                    if mask >> i & 1:
                        assert missing.pop(addr + i) == byte
                pending.append(t + rng.randint(1, 39))
                addr = None
        await tick(dut)
    raise AssertionError("commit timeout")


@cocotb.test()
async def commits(dut: object) -> None:
    await start(dut)
    rng = Random(81)
    await frame(dut, rng, 0, abort=True)
    for n in range(2):
        await frame(dut, rng, n)
    drive(dut, frame_start=1)
    await tick(dut)
    drive(
        dut,
        frame_start=0,
        final_valid=1,
        final_plane=0,
        final_x=1,
        final_y=0,
        final_keep=15,
        final_frame_last=0,
    )
    await tick(dut)
    drive(dut, final_valid=0)
    await tick(dut)
    check(dut, fault=1, commit_pulse=0)
