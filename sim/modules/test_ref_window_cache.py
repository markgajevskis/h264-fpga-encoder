# Copyright 2026 Mark Gajevskis
# SPDX-License-Identifier: Apache-2.0

from collections import deque
from dataclasses import dataclass
from random import Random

import cocotb
import pytest
from bench import check, drive, ready, reset, run, sample, start, tick
from cocotb.triggers import Timer

Beat = tuple[int, int, int]


@pytest.mark.parametrize(
    ("width", "height", "reads"),
    [(4, 3, 8), (6, 3, 3), (6, 6, 8), (8, 5, 16), (80, 3, 8), (4, 543, 8)],
)
def test_ref_window_cache(width: int, height: int, reads: int) -> None:
    run(__file__, W_MBS=width, H_MBS=height, READS=reads)


@dataclass
class Burst:
    address: int
    values: deque[int]
    picture: int
    end_pair: bool
    due: int = 0


class Window:
    """Track absolute picture positions independently of the circular store.

    ``meet`` makes loading and searching meet in the clock of the last read before the window moves on.
    It names the signal of the loading: "finish" keeps the last beat of a pair for that clock, unless a
    search waits for it, and "begin_pair" times the commands of some pairs so that the next pair begins then.
    ``met`` counts the clocks in which both happen.

    In a picture of more than 512 lines most searches read only their last beat, to save time.
    """

    def __init__(self, dut: object, meet: str = "") -> None:
        self.dut = dut
        self.width, self.height, self.reads = sample(dut, "W_MBS", "H_MBS", "READS")
        self.rng = Random(72)
        self.time = self.picture = self.mb = self.issued = self.complete = 0
        self.pending: deque[Burst] = deque()
        self.held: Burst | None = None
        self.columns = self.width // 2
        self.total = self.columns * self.height
        self.size = 384 * self.width * self.height
        self.highest = 2**28 - self.size
        self.meet, self.met = meet, 0
        self.tall = self.height > 512
        self.fast = meet != ""
        self.lines: dict[int, int] = {}
        self.ram: dict[int, int] = {}
        self.bases = (0, 256 * self.width * self.height, 320 * self.width * self.height)

    def commit(self, base: int) -> None:
        self.picture += 1
        self.base = base
        self.mb = self.issued = self.complete = 0
        self.lines.clear()
        self.ram = {i: self.rng.getrandbits(128) for i in range(base, base + self.size, 16)}
        self.ram[base], self.ram[base + self.size - 16] = 0, 2**128 - 1

    def address(self, plane: int, row: int, col: int) -> int:
        stride = self.width * (8 if plane else 16)
        return self.base + self.bases[plane] + row * stride + col * 16

    def pair(self) -> dict[int, int]:
        """Map every required line start to its legal burst size, including page splits."""
        y, k = divmod(self.issued, self.columns)
        assert y < self.height
        keep = max(0, self.mb // 2 - int(self.mb % self.width >= 2))
        assert self.issued < keep + 5, "a search still needs this place"
        lines = {}
        for plane, size, margin in [(0, 16, 7), (1, 8, 3), (2, 8, 3)]:
            beats = 1 if plane else 2
            lo = max(0, y * size - margin)
            hi = min(self.height * size, (y + 1) * size + margin)
            for row in range(lo, hi):
                addr = self.address(plane, row, k * beats)
                if beats == 2 and addr % 4096 == 4080:
                    lines[addr] = lines[addr + 16] = 1
                else:
                    lines[addr] = beats
        return lines

    def command(self, stall: bool, turn: int | None) -> bool:
        if self.held:
            check(self.dut, m_cmd_valid=1, m_cmd_addr=self.held.address, m_cmd_len=len(self.held.values) - 1)
        elif self.dut.m_cmd_valid.value:
            addr, length = sample(self.dut, "m_cmd_addr", "m_cmd_len")
            assert addr % 16 == 0 and addr % 4096 + 16 * (length + 1) <= 4096
            if not self.lines:
                self.lines = self.pair()
            assert self.lines.pop(addr, 0) == length + 1, (self.issued, hex(addr), length)
            data = deque(self.ram[addr + 16 * i] for i in range(length + 1))
            self.held = Burst(addr, data, self.picture, not self.lines)
            if not self.lines:
                self.issued += 1
        grant = not stall and (self.fast or bool(ready(self.rng)))
        if self.meet == "begin_pair" and len(self.lines) == 1 and self.issued % 4 == 2 and self.searchable():
            # Its last command follows one clock after this one, and the next pair begins another clock later.
            k = self.mb // 2
            room = self.issued + 1 - k < (4 if k % self.columns else 5)
            grant = turn == 2 and room
        if self.held and grant:
            self.held.due = self.time + 1 + (0 if self.fast else self.rng.randrange(201))
            self.pending.append(self.held)
            assert len(self.pending) <= self.reads
            self.held = None
        return grant

    def searchable(self) -> bool:
        # Count through the right neighbour, stopping at the end of the row.
        y, x = divmod(self.mb, self.width)
        return self.complete >= y * self.columns + min(x // 2 + 2, self.columns)

    async def step(
        self, beat: Beat | None = None, left: int = -1, base: int | None = None, stall: bool = False
    ) -> None:
        """Advance one clock. ``left`` counts the reads of a search down to 0."""
        check(self.dut, m_rdata_ready=1, m_cmd_we=0, m_wdata_valid=0, fault=0)
        last = left == 0
        # Clocks until the window moves on, which it does after every second macroblock.
        turn = left if self.mb % 2 and left >= 0 else None
        data = end = 0
        send = bool(self.pending and self.pending[0].due <= self.time and (self.fast or ready(self.rng)))
        if send and self.meet == "finish":
            burst = self.pending[0]
            if burst.end_pair and self.searchable():
                send = turn == 0
        if send:
            burst = self.pending[0]
            data = burst.values.popleft()
            if not burst.values:
                end = 1
                self.pending.popleft()
                if burst.end_pair and burst.picture == self.picture:
                    self.complete += 1
        grant = self.command(stall, turn)
        if base is not None:
            self.commit(base)
        if beat:
            plane, row, col = beat
            drive(self.dut, ref_rd_plane=plane, ref_rd_row=row, ref_rd_col=col)
        drive(
            self.dut,
            commit_pulse=base is not None,
            ref_base=base or 0,
            ref_rd_valid=beat is not None,
            ref_rd_last=last,
            m_cmd_ready=grant,
            m_rdata_valid=send,
            m_rdata=data,
            m_rlast=end,
        )
        self.mb += int(last)
        if self.meet:
            await Timer(1, unit="ns")
            self.met += all(sample(self.dut, "advance", self.meet))
        await tick(self.dut)
        self.time += 1
        check(self.dut, ref_rd_data_valid=beat is not None, fault=0, ref_ready=self.searchable())
        if beat:
            check(self.dut, ref_rd_beat=self.ram[self.address(*beat)])

    def search(self) -> list[Beat]:
        y, x = divmod(self.mb, self.width)
        beats = []
        for plane, size, margin, radius in [(0, 16, 7, 2), (1, 8, 3, 1), (2, 8, 3, 1)]:
            center = x * size // 16
            for line in range(y * size - margin, (y + 1) * size + margin):
                row = min(max(line, 0), self.height * size - 1)
                for beat in range(center - radius, center + radius + 1):
                    col = min(max(beat, 0), self.width * size // 16 - 1)
                    beats.append((plane, row, col))
        assert len(beats) == 234
        return beats

    async def run_picture(self, pauses: bool) -> None:
        self.fast |= self.tall
        for _ in range(self.width * self.height):
            for _ in range(5000):
                if self.searchable():
                    break
                await self.step()
            else:
                raise AssertionError(f"search timeout at macroblock {self.mb}")
            beats = self.search()
            if self.tall and 8 < self.mb < 511 * self.width:
                beats = beats[-1:]
            if pauses:
                self.rng.shuffle(beats)
            for left, beat in zip(reversed(range(len(beats))), beats, strict=True):
                while pauses and not ready(self.rng):
                    await self.step()
                await self.step(beat, left)
        assert self.issued == self.complete == self.total and not self.lines
        assert not self.pending and not self.held
        for _ in range(10):
            await self.step()


@cocotb.test()
async def margins(dut: object) -> None:
    await start(dut)
    window = Window(dut)
    await window.step(base=0xFF0)
    await window.run_picture(pauses=False)
    # An I picture makes no searches. Let the cache fill all five places and wait.
    await window.step(base=0)
    for _ in range(12000):
        await window.step()
        if window.complete == 5:
            break
    assert window.complete == 5
    for _ in range(50):
        await window.step()
    await window.step(base=window.highest - 16)
    await window.run_picture(pauses=True)


@cocotb.test()
async def loading_meets_the_search(dut: object) -> None:
    await start(dut)
    for meet in ("finish", "begin_pair"):
        window = Window(dut, meet)
        await window.step(base=0)
        await window.run_picture(pauses=False)
        assert window.met


@cocotb.test()
async def replace_picture(dut: object) -> None:
    await start(dut)
    window = Window(dut)
    await window.step(base=0)
    for _ in range(20):
        await window.step(stall=True)
        if window.held:
            break
    assert window.held
    await reset(dut)
    check(dut, m_cmd_valid=0, ref_ready=0, ref_rd_data_valid=0, fault=0)
    window = Window(dut)
    await window.step(base=0)
    for _ in range(100):
        await window.step()
        if len(window.pending) == window.reads:
            break
    assert len(window.pending) == window.reads
    # The arbiter and its memory model reset together with the cache.
    drive(dut, m_cmd_ready=0, m_rdata_valid=0)
    await reset(dut)
    check(dut, m_cmd_valid=0, ref_ready=0, ref_rd_data_valid=0, fault=0)
    window = Window(dut)
    await window.step(base=0)
    # Commit between the two beats of a luma read.
    for _ in range(300):
        await window.step()
        if window.pending and len(window.pending[0].values) == 1:
            break
    assert window.pending and len(window.pending[0].values) == 1
    await window.step(base=window.highest)
    # Let the final command of the pair transfer before stalling its successor.
    for _ in range(3000):
        await window.step()
        if window.issued and not window.held:
            break
    assert window.pending[-1].end_pair
    window.pending[-1].due = window.time + 200
    for _ in range(100):
        await window.step(stall=True)
        if window.held:
            break
    assert window.held and window.pending
    await window.step(base=0x10000, stall=True)
    await window.step(base=0xFF0, stall=True)
    # Start reading with every place in use. The left neighbour must survive the first advance.
    for _ in range(12000):
        await window.step()
        if window.complete == 5:
            break
    assert window.complete == 5
    await window.run_picture(pauses=False)


@cocotb.test()
async def bad_reads(dut: object) -> None:
    await start(dut)
    # A read without a picture, the end of a search without a read, and data nobody asked for.
    for inputs in (("ref_rd_valid",), ("ref_rd_last",), ("m_rdata_valid",), ("m_rdata_valid", "m_rlast")):
        await reset(dut)
        check(dut, fault=0)
        drive(dut, **dict.fromkeys(inputs, 1))
        await tick(dut)
        drive(dut, **dict.fromkeys(inputs, 0))
        for _ in range(2):
            check(dut, fault=1, ref_rd_data_valid=0)
            await tick(dut)
    # A read in the clock of a commit.
    await reset(dut)
    window = Window(dut)
    await window.step(base=0)
    for _ in range(5000):
        if window.searchable():
            break
        await window.step()
    check(dut, ref_ready=1, fault=0)
    drive(dut, ref_rd_valid=1, commit_pulse=1, m_cmd_ready=0, m_rdata_valid=0)
    await tick(dut)
    drive(dut, ref_rd_valid=0, commit_pulse=0)
    check(dut, fault=1, ref_rd_data_valid=0)
    for base, length, wrong in [(0, 2, 1), (0xFF0, 1, 0)]:
        await reset(dut)
        window = Window(dut)
        await window.step(base=base)
        for _ in range(20):
            await window.step()
            if window.pending:
                break
        assert len(window.pending[0].values) == length
        drive(dut, m_rdata_valid=1, m_rlast=wrong)
        await tick(dut)
        drive(dut, m_rdata_valid=0)
        await tick(dut)
        check(dut, fault=1)
