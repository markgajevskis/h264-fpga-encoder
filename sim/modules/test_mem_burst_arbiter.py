# Copyright 2026 Mark Gajevskis
# SPDX-License-Identifier: Apache-2.0

from collections import deque
from random import Random

import cocotb
import pytest
from bench import check, drive, pack, ready, reset, run, sample, start, tick
from cocotb.triggers import Timer

N = 3


@pytest.mark.parametrize("depth", [3, 16])
def test_mem_burst_arbiter(depth: int) -> None:
    run(__file__, "mem_burst_pkg", N_CLIENTS=N, TAG_DEPTH=depth)


async def traffic(dut: object, rng: Random, abort: bool) -> None:
    (depth,) = sample(dut, "TAG_DEPTH")
    commands = []
    for client in range(N):
        items = []
        for i in range(24):
            length = 0 if i == 0 else 15 if i == 1 else rng.randrange(6)
            write = i >= 2 and (i < 6 or rng.randrange(2))
            items.append((int(write), 4096 * (i * N + client), length))
        commands.append(deque(items))
    # Keep arbitration independent of the order in which the return channels drain.
    order = deque(range(N))
    reads = deque()
    responses = deque()
    writes = deque()
    valid = [False] * N
    lock = None
    reader = None
    writer = None
    full = False
    for t in range(4000):
        for i in order:
            valid[i] = bool(commands[i]) and (valid[i] or t < 20 or ready(rng))
        heads = [q[0] if q else (0, 0, 0) for q in commands]
        we, address, lengths = zip(*heads, strict=True)
        client = lock if lock is not None else next((i for i in order if valid[i]), None)
        grant = client is not None and not writes
        if grant:
            write, addr, length = heads[client]
            grant = (len(responses) if write else sum(beat[-1] for beat in reads)) < depth
            full |= not grant
        cmd_ready = ready(rng)
        wready = ready(rng)
        rready = rng.getrandbits(N)
        if writes and writer is None and ready(rng):
            writer = writes[0]
        if reads and reader is None and t > 20 and ready(rng):
            reader = reads[0]
        response = bool(responses) and ready(rng) and t % 13 == 0
        wi, data, mask, last = writer or (0, 0, 0, 0)
        ri, word, end = reader or (0, 0, 0)
        drive(
            dut,
            c_cmd_valid=pack(valid, 1),
            c_cmd_we=pack(we, 1),
            c_cmd_addr=pack(address, 28),
            c_cmd_len=pack(lengths, 8),
            m_cmd_ready=cmd_ready,
            c_wdata_valid=int(writer is not None) << wi,
            c_wdata=data << (128 * wi),
            c_wstrb=mask << (16 * wi),
            c_wlast=last << wi,
            m_wdata_ready=wready,
            m_wresp_valid=response,
            c_rdata_ready=rready,
            m_rdata_valid=reader is not None,
            m_rdata=word,
            m_rlast=end,
        )
        await Timer(1, unit="ns")
        check(
            dut,
            m_cmd_valid=grant,
            c_cmd_ready=(1 << client) if grant and cmd_ready else 0,
            c_wresp_valid=1 << responses[0] if response else 0,
            m_wdata_valid=writer is not None,
            c_wdata_ready=(1 << writes[0][0]) if writes and wready else 0,
            c_rdata_valid=int(reader is not None) << ri,
        )
        if response:
            responses.popleft()
        if reader:
            accept = (rready >> ri) & 1
            check(dut, m_rdata_ready=accept, c_rlast=end << ri)
            assert (int(dut.c_rdata.value) >> (128 * ri)) % 2**128 == word
            if accept:
                reads.popleft()
                reader = None
        if writer:
            check(dut, m_wdata=data, m_wlast=last, m_wstrb=mask)
            if wready:
                writes.popleft()
                if last:
                    responses.append(wi)
                writer = None
        if grant:
            check(dut, m_cmd_addr=addr, m_cmd_len=length, m_cmd_we=write)
            lock = client
            if cmd_ready:
                lock = None
                order.rotate(-order.index(client) - 1)
                commands[client].popleft()
                valid[client] = False
                for k in range(length + 1):
                    if write:
                        writes.append((client, rng.getrandbits(128), rng.getrandbits(16), k == length))
                    else:
                        reads.append((client, rng.getrandbits(128), k == length))
        await tick(dut)
        if abort and t == 10:
            await reset(dut)
            return
        if not any(commands) and not reads and not writes and not responses:
            assert full
            return
    raise AssertionError("arbiter timeout")


@cocotb.test()
async def routing(dut: object) -> None:
    rng = Random(76)
    await start(dut)
    await traffic(dut, rng, True)
    await traffic(dut, rng, False)
