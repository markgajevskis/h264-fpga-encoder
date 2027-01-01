# Copyright 2026 Mark Gajevskis
# SPDX-License-Identifier: Apache-2.0

from random import Random

import cocotb
import pytest
from bench import check, drive, ready, reset, run, start, tick
from cocotb.triggers import Timer

W, H = 64, 80
LINES = 34


@pytest.mark.parametrize(("crop", "ring"), [(0, LINES), (14, LINES), (14, 40)])
def test_vid_in_strip_buffer(crop: int, ring: int) -> None:
    rows = 3 if crop else H // 16
    run(__file__, "ring_ram", W_MBS=W // 16, H_MBS=rows, STRIP_LINES=ring, CROP_BOTTOM=crop)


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


async def send(dut: object, first: int, beats: int) -> None:
    for i in range(beats):
        drive(dut, s_tvalid=1, s_tuser=i == 0, s_tlast=(i + 1) % (W // 2) == 0, s_tdata=first + i)
        await Timer(1, unit="ns")
        check(dut, s_tready=1, src_rows_ready=i // (12 * W), fault=0)
        await tick(dut)


async def short_picture(dut: object, first: int, following: bool) -> None:
    """The buffer has room for the 34 visible lines. Hold the next picture until the final release."""
    beats = LINES * W * 3 // 4
    await send(dut, first, beats)
    check(dut, s_tready=0, src_rows_ready=3, fault=0)
    # The picture can wait intact before the reader starts.
    drive(dut, s_tvalid=following, s_tuser=1, s_tlast=0, s_tdata=4096)
    drive(dut, ry_valid=1, ry_addr=0, rd_check=1)
    await tick(dut)
    check(dut, ry_data=first, fault=0)
    drive(dut, ry_addr=W * LINES - 2)
    await tick(dut)
    check(dut, ry_data=first + beats - 1, fault=0)
    drive(dut, ry_valid=0)


async def cropped(dut: object) -> None:
    # Reset in the last luma pair, after its even line, after its CbCr line, and while the next picture waits.
    line, beats = W // 2, LINES * W * 3 // 4
    for n, sent in enumerate((beats - 3 * line + 5, beats - 2 * line + 5, beats - 5, beats)):
        await send(dut, 9000 + n, sent)
        drive(dut, s_tvalid=1, s_tuser=sent == beats, s_tlast=0)
        await tick(dut)
        drive(dut, s_tvalid=0)
        await reset(dut)
        await Timer(1, unit="ns")
        check(dut, s_tready=1, src_rows_ready=0, fault=0)
        await short_picture(dut, 100 * n, False)
        drive(dut, src_row_release=1)
        for _ in range(3):
            await tick(dut)
        drive(dut, src_row_release=0)
    # The first and second pair below the picture, and the last one of the strip.
    missing = [("ry", W * LINES), ("ry", W * LINES + 2), ("ry", W * 48 - 2)]
    missing += [("rc", W * LINES // 4), ("rc", W * LINES // 4 + 1), ("rc", W * 48 // 4 - 1)]
    for plane, address in missing:
        await short_picture(dut, 0, True)
        drive(dut, src_row_release=1)
        for _ in range(3):
            check(dut, s_tready=0, src_rows_ready=3, fault=0)
            await tick(dut)
        drive(dut, src_row_release=0)
        check(dut, s_tready=1, src_rows_ready=0, fault=0)
        await short_picture(dut, 4096, False)
        # Its strip is complete and still owned.
        drive(dut, **{f"{plane}_valid": 1, f"{plane}_addr": address})
        await tick(dut)
        check(dut, fault=1)
        drive(dut, ry_valid=0, rc_valid=0)
        await reset(dut)


@cocotb.test()
async def wrap(dut: object) -> None:
    rng = Random(87)
    await start(dut)
    if int(dut.CROP_BOTTOM.value):
        await cropped(dut)
        return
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
