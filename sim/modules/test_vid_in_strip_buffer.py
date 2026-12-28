# Copyright 2026 Mark Gajevskis
# SPDX-License-Identifier: Apache-2.0

from random import Random

import cocotb
from bench import check, drive, ready, reset, run, start, tick
from cocotb.triggers import Timer

W, H = 64, 80
LINES = 34


def test_vid_in_strip_buffer() -> None:
    run(__file__, "ring_ram", W_MBS=W // 16, H_MBS=H // 16, STRIP_LINES=LINES)


async def picture(dut: object, rng: Random) -> None:
    y = bytes([0, 0, 255, 255]) + rng.randbytes(W * H - 4)
    cb, cr = rng.randbytes(W * H // 4), rng.randbytes(W * H // 4)
    stream = bytearray()
    for i in range(0, len(y), 2 * W):
        stream.extend(y[i : i + W])
        for j in range(i // 4, i // 4 + W // 2):
            stream.extend((cb[j], cr[j]))
        stream.extend(y[i + W : i + 2 * W])
    pos = read = released = 0
    waiting = False
    held = None
    plane = None
    for _ in range(15000):
        completed = pos // (24 * W)
        capacity = (16 * released + LINES) * W * 3 // 2
        space = pos < min(len(stream), capacity)
        valid = pos < len(stream) and (waiting or ready(rng))
        consume = completed > released and (not space or read < W) and ready(rng)
        addr = released * W * 16 + 2 * read
        caddr = addr // 4
        last = consume and read == 8 * W - 1
        drive(
            dut,
            s_tvalid=valid,
            s_tuser=pos == 0,
            s_tlast=pos % W == W - 2,
            s_tdata=int.from_bytes(stream[pos : pos + 2], "little"),
            src_row_release=last,
            ry_valid=consume,
            ry_addr=addr,
            rc_valid=consume,
            rc_addr=caddr,
            rc_is_cr=read % 2,
            rd_check=1,
        )
        await Timer(1, unit="ns")
        check(dut, s_tready=space, src_rows_ready=completed, fault=0)
        waiting = valid and not space
        if valid and space:
            pos += 2
        await tick(dut)
        if consume:
            held = int.from_bytes(y[addr : addr + 2], "little")
            plane = read % 2
            read += 1
        if plane is not None and completed > released:
            check(dut, rc_data=(cb, cr)[plane][caddr])
        if held is not None:
            check(dut, ry_data=held)
        if last:
            released += 1
            read = 0
            if released == H // 16:
                assert pos == len(stream)
                check(dut, src_rows_ready=0, s_tready=1, fault=0)
                return
    raise AssertionError("strip timeout")


@cocotb.test()
async def wrap(dut: object) -> None:
    rng = Random(87)
    await start(dut)
    for _ in range(2):
        await picture(dut, rng)
    drive(dut, s_tvalid=0, ry_valid=0, rc_valid=0, src_row_release=0)
    for error in [
        {"s_tvalid": 1, "s_tuser": 0},
        {"s_tvalid": 1, "s_tuser": 1, "s_tlast": 1},
        {"src_row_release": 1},
        {"rc_valid": 1},
        {"ry_valid": 1},
    ]:
        drive(dut, **error)
        await tick(dut)
        check(dut, fault=1)
        drive(dut, **dict.fromkeys(error, 0))
        await tick(dut)
        check(dut, fault=1)
        await reset(dut)
        check(dut, fault=0)
    drive(dut, s_tvalid=1, s_tuser=1, s_tlast=0)
    await tick(dut)
    drive(dut, s_tuser=0)
    for _ in range(39):
        await tick(dut)
    await reset(dut)
    check(dut, src_rows_ready=0, fault=0)
