# Copyright 2026 Mark Gajevskis
# SPDX-License-Identifier: Apache-2.0

from collections import deque
from random import Random

import cocotb
from bench import check, drive, ready, reset, run, sample, start, tick
from cocotb.triggers import Timer

W, H = 96, 96
BASE = 0xFF0


def test_ref_window_cache() -> None:
    run(__file__, W_MBS=W // 16, H_MBS=H // 16)


def window(row: int) -> set[int]:
    offsets = set()
    for base, width, height, size, margin in [
        (0, W, H, 16, 7),
        (W * H, W // 2, H // 2, 8, 4),
        (5 * W * H // 4, W // 2, H // 2, 8, 4),
    ]:
        lo = max(0, row * size - margin)
        hi = min(height, (row + 1) * size + margin)
        offsets.update(range(base + lo * width, base + hi * width, 16))
    return offsets


async def replace_picture(dut: object) -> None:
    """Commit during the first burst. Drain its replies before refilling at the selected base."""
    drive(dut, commit_pulse=1, ref_base=0, m_cmd_ready=1)
    await tick(dut)
    drive(dut, commit_pulse=0)
    for _ in range(12):
        if dut.m_cmd_valid.value:
            break
        await tick(dut)
    check(dut, m_cmd_valid=1, m_cmd_addr=0, m_cmd_len=W // 16 - 1)
    await tick(dut)
    for i in range(W // 16):
        drive(dut, commit_pulse=i == 2, ref_base=BASE, m_rdata_valid=1, m_rdata=i, m_rlast=i == W // 16 - 1)
        check(dut, m_rdata_ready=1, ref_rows_ready=0)
        await tick(dut)
    drive(dut, m_rdata_valid=0, m_cmd_ready=0)
    check(dut, ref_rows_ready=0, fault=0)


@cocotb.test()
async def margins(dut: object) -> None:
    rng = Random(72)
    ram = {i: rng.getrandbits(128) for i in range(0, W * H * 3 // 2, 16)}
    ram[0], ram[max(ram)] = 0, 2**128 - 1
    await start(dut)
    for abort in (True, False):
        if abort:
            drive(dut, commit_pulse=1, ref_base=BASE)
            await tick(dut)
            drive(dut, commit_pulse=0)
        else:
            await replace_picture(dut)
        check(dut, ref_rows_ready=0)
        fetched = set()
        held = None
        pending = deque()
        released = published = 0
        requests = []
        windows = [window(i) for i in range(H // 16)]
        for t in range(12000):
            if abort and t == 117:
                drive(dut, m_rdata_valid=0, m_cmd_ready=0, pred_rd_valid=0)
                await reset(dut)
                check(dut, m_cmd_valid=0, ref_rows_ready=0, pred_rd_data_valid=0, fault=0)
                break
            if published > released and not requests:
                requests = sorted(windows[released])
                rng.shuffle(requests)
            read = bool(requests) and ready(rng)
            if read:
                request = requests.pop()
                drive(dut, pred_rd_addr=request // 4)
            release = read and not requests
            grant = ready(rng)
            send = bool(pending) and ready(rng)
            drive(
                dut,
                pred_rd_valid=read,
                ref_row_release=release,
                m_cmd_ready=grant,
                m_rdata_valid=send,
                m_rdata=ram[pending[0]] if send else 0,
                m_rlast=send and len(pending) == 1,
            )
            await Timer(1, unit="ns")
            check(dut, m_wdata_valid=0, fault=0, ref_rows_ready=published, m_rdata_ready=bool(pending))
            if published < len(windows) and windows[published] <= fetched:
                published += 1
            if held:
                check(dut, m_cmd_valid=1, m_cmd_addr=held[0], m_cmd_len=held[1])
            if dut.m_cmd_valid.value:
                check(dut, m_cmd_we=0)
                addr, length = sample(dut, "m_cmd_addr", "m_cmd_len")
                size = 16 * (length + 1)
                assert not pending and addr % 16 == 0 and size <= 256 and addr % 4096 + size <= 4096
                held = None if grant else (addr, length)
                if grant:
                    pending.extend(range(addr - BASE, addr - BASE + size, 16))
            if send:
                addr = pending.popleft()
                assert addr not in fetched
                fetched.add(addr)
            await tick(dut)
            check(dut, pred_rd_data_valid=read, fault=0)
            if read:
                check(dut, pred_rd_beat=ram[request])
            if release:
                released += 1
                if released == len(windows):
                    assert fetched == ram.keys() and not pending
                    break
        else:
            raise AssertionError("cache timeout")
