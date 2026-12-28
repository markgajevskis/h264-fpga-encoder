# Copyright 2026 Mark Gajevskis
# SPDX-License-Identifier: Apache-2.0

from collections import deque
from random import Random

import cocotb
from bench import check, drive, ready, run, sample, tick
from cocotb.clock import Clock
from cocotb.triggers import FallingEdge, Timer


def test_mem_burst_axi4() -> None:
    run(__file__, "axi_async_fifo", FIFO_DEPTH=4)


def channel(dut: object, name: str, held: dict) -> tuple | None:
    prefix = "m_axi_" + name
    fields = (
        ("data", "strb", "last")
        if name == "w"
        else ("addr", "len", "id", "size", "burst", "lock", "cache", "prot", "qos")
    )
    valid, take, *payload = sample(dut, *(prefix + key for key in ("valid", "ready", *fields)))
    if name in held:
        assert valid and held.pop(name) == payload
    if not valid:
        return None
    if name != "w":
        address, length, *attrs = payload
        assert attrs == [0, 4, 1, 0, 3, 0, 0]
        assert address % 16 == 0 and length < 16 and address % 4096 + 16 * (length + 1) <= 4096
    if not take:
        held[name] = payload
        return None
    return tuple(payload[: len(fields) if name == "w" else 2])


async def memory(dut: object, commands: list, words: list, expected: deque) -> None:
    rng = Random(72)
    ram = {}
    aw = deque((a, n) for we, a, n in commands if we)
    ar = deque((a, n) for we, a, n in commands if not we)
    beats = deque(words)
    writes, reads, data, acks = deque(), deque(), deque(), deque()
    held = {}
    rvalid = bvalid = False
    for t in range(6000):
        rvalid = rvalid or bool(reads and reads[0][0] <= t and ready(rng))
        bvalid = bvalid or bool(acks and acks[0] <= t and ready(rng))
        drive(
            dut,
            m_axi_awready=t > 12 and ready(rng),
            m_axi_arready=ready(rng),
            m_axi_wready=ready(rng),
            m_axi_bvalid=bvalid,
            m_axi_rvalid=rvalid,
        )
        if rvalid:
            _, value, last = reads[0]
            drive(dut, m_axi_rdata=value, m_axi_rlast=last)
        await Timer(1, unit="ns")
        if bvalid and dut.m_axi_bready.value:
            bvalid = False
            acks.popleft()
        if rvalid and dut.m_axi_rready.value:
            rvalid = False
            reads.popleft()
        address = channel(dut, "aw", held)
        if address:
            assert address == aw.popleft()
            a, n = address
            writes.extend((a + 16 * i, i == n) for i in range(n + 1))
        word = channel(dut, "w", held)
        if word:
            assert word == beats.popleft()
            data.append(word)
        if writes and data:
            a, end = writes.popleft()
            value, strobe, last = data.popleft()
            assert last == end
            for i, byte in enumerate(value.to_bytes(16, "little")):
                if strobe >> i & 1:
                    ram[a + i] = byte
            if end:
                acks.append(t + rng.randint(2, 25))
        address = channel(dut, "ar", held)
        if address:
            assert address == ar.popleft()
            a, n = address
            for i in range(n + 1):
                value = int.from_bytes(bytes(ram.get(a + 16 * i + j, 0) for j in range(16)), "little")
                reads.append((t + rng.randint(1, 20), value, i == n))
                expected.append((value, i == n))
        await FallingEdge(dut.ui_clk)
        if not any([aw, ar, beats, writes, reads, data, acks, held]):
            drive(dut, m_axi_bvalid=0, m_axi_rvalid=0)
            return
    raise AssertionError("AXI timeout")


async def restart(dut: object) -> None:
    drive(dut, rst=1, ui_rst=1, s_cmd_valid=0, s_wdata_valid=0, m_axi_rvalid=0, m_axi_bvalid=0)
    for _ in range(4):
        await tick(dut)
    drive(dut, rst=0, ui_rst=0)
    for _ in range(4):
        await tick(dut)
    check(dut, s_rdata_valid=0, s_wresp_valid=0, fault=0)


@cocotb.test()
async def bursts(dut: object) -> None:
    rng = Random(132)
    for signal, period in [(dut.clk, 10), (dut.ui_clk, 13)]:
        cocotb.start_soon(Clock(signal, period, unit="ns").start(start_high=False))
    await restart(dut)
    drive(dut, s_cmd_valid=1, s_cmd_we=1, s_cmd_len=0, s_cmd_addr=0, m_axi_awready=0)
    for _ in range(8):
        await tick(dut)
    check(dut, m_axi_awvalid=1)
    await restart(dut)
    commands = []
    words = []
    for i in range(24):
        n = (0, 15, rng.randrange(16))[i % 3]
        addr = i * 4096 if i != 0 else (1 << 28) - 16
        commands.extend([(1, addr, n), (0, addr + 256 if i else 0, n)])
        for k in range(n + 1):
            words.append((rng.getrandbits(128), rng.choice([0, 65535, rng.getrandbits(16)]), k == n))
    reads = [(0, a, n) for we, a, n in commands if we]
    expected = deque()
    slave = cocotb.start_soon(memory(dut, commands + reads, words, expected))
    pending = deque(commands)
    data = deque(words)
    responses = 0
    received = 0
    held = None
    for _ in range(6000):
        we, a, n = pending[0] if pending else (0, 0, 0)
        value, mask, last = data[0] if data else (0, 0, 0)
        take = ready(rng)
        drive(
            dut,
            s_cmd_valid=bool(pending),
            s_cmd_we=we,
            s_cmd_addr=a,
            s_cmd_len=n,
            s_wdata_valid=bool(data),
            s_wdata=value,
            s_wstrb=mask,
            s_wlast=last,
            s_rdata_ready=take,
        )
        await Timer(1, unit="ns")
        check(dut, fault=0)
        if pending and dut.s_cmd_ready.value:
            pending.popleft()
        if data and dut.s_wdata_ready.value:
            data.popleft()
        if dut.s_wresp_valid.value:
            responses += 1
            if responses == len(reads):
                pending.extend(reads)
        if held:
            check(dut, s_rdata_valid=1)
        if dut.s_rdata_valid.value:
            pair = sample(dut, "s_rdata", "s_rlast")
            assert pair == expected[0]
            held = None if take else pair
            if take:
                expected.popleft()
                received += 1
        await tick(dut)
        if slave.done() and not pending and not expected and not data and responses == len(reads):
            await slave
            assert received == 2 * len(words)
            break
    else:
        raise AssertionError("core timeout")
    for field in ("bid", "bresp", "rid", "rresp"):
        await restart(dut)
        ch = field[0]
        drive(dut, m_axi_awready=1, m_axi_arready=1, m_axi_wready=1)
        drive(
            dut,
            s_cmd_valid=1,
            s_cmd_we=ch == "b",
            s_cmd_len=0,
            s_cmd_addr=0,
            s_wdata_valid=ch == "b",
            s_wlast=1,
        )
        await tick(dut)
        drive(dut, s_cmd_valid=0, s_wdata_valid=0, s_rdata_ready=1)
        for _ in range(10):
            await FallingEdge(dut.ui_clk)
        drive(dut, **{"m_axi_" + field: 1, "m_axi_" + ch + "valid": 1}, m_axi_rlast=1)
        await FallingEdge(dut.ui_clk)
        drive(dut, **{"m_axi_" + field: 0, "m_axi_" + ch + "valid": 0})
        for _ in range(8):
            await tick(dut)
        check(dut, fault=1)
