# Copyright 2026 Mark Gajevskis
# SPDX-License-Identifier: Apache-2.0

"""Macroblock headers and CAVLC neighbour contexts (H.264 clauses 7.3.5 and 9.2)."""

from .bitstream import BitWriter
from .cavlc import write_block
from .mode_decision import Decision
from .scan import CHROMA, LUMA

# Table 9-4 indexed by codeNum, with columns for Intra 4x4 and inter.
# fmt: off
_CBP_OF_CODENUM = (
    (47,  0), (31, 16), (15,  1), ( 0,  2), (23,  4), (27,  8), (29, 32), (30,  3),  # codeNum 0 to 7
    ( 7,  5), (11, 10), (13, 12), (14, 15), (39, 47), (43,  7), (45, 11), (46, 13),  # codeNum 8 to 15
    (16, 14), ( 3,  6), ( 5,  9), (10, 31), (12, 35), (19, 37), (21, 42), (26, 44),  # codeNum 16 to 23
    (28, 33), (35, 34), (37, 36), (42, 40), (44, 39), ( 1, 43), ( 2, 45), ( 4, 46),  # codeNum 24 to 31
    ( 8, 17), (17, 18), (18, 20), (20, 24), (24, 19), ( 6, 21), ( 9, 26), (22, 28),  # codeNum 32 to 39
    (25, 23), (32, 27), (33, 29), (34, 30), (36, 22), (40, 25), (38, 38), (41, 41),  # codeNum 40 to 47
)
# fmt: on


def _codenum_of_cbp(column: int) -> dict[int, int]:
    """One column of the table the other way round: coded_block_pattern -> codeNum."""
    inverse = {pair[column]: codenum for codenum, pair in enumerate(_CBP_OF_CODENUM)}
    assert sorted(inverse) == list(range(48))
    return inverse


CBP_TO_CODENUM_INTRA_NXN = _codenum_of_cbp(0)
CBP_TO_CODENUM_INTER = _codenum_of_cbp(1)


def _context(counts: list[list[int]], x: int, y: int) -> int:
    left = counts[y][x - 1] if x else 0
    above = counts[y - 1][x] if y else 0
    return (left + above + 1) // 2 if x and y else left + above


class Slice:
    """Track coded QP, skip runs, mode predictors and TotalCoeff in raster order."""

    def __init__(self, bw: BitWriter, is_p: bool, qp: int, width: int, height: int) -> None:
        self.bw = bw
        self.is_p = is_p
        self.qp = qp
        self.skipped = 0
        self.counts = [[[0] * (width * n) for _ in range(height * n)] for n in (4, 2, 2)]
        self.modes = [[2] * (width * 4) for _ in range(height * 4)]

    def _write_modes(self, modes: list[int], x: int, y: int) -> None:
        for (i, j), mode in zip(LUMA, modes, strict=True):
            row, col = y * 4 + i, x * 4 + j
            pred = min(self.modes[row - 1][col], self.modes[row][col - 1]) if row and col else 2
            self.bw.write_bits(1, int(mode == pred))
            if mode != pred:
                self.bw.write_bits(3, mode - int(mode > pred))
            self.modes[row][col] = mode

    def _header(self, decision: Decision, x: int, y: int, qp: int) -> None:
        mb = decision.mb
        pattern = (mb.chroma_pattern << 4) | mb.luma_pattern
        offset = 5 if self.is_p else 0
        if mb.intra is not None:
            if mb.luma.dc:
                kind = 1 + mb.intra.mode16 + 4 * mb.chroma_pattern + 12 * bool(mb.luma_pattern)
                self.bw.ue(offset + kind)
            else:
                self.bw.ue(offset)
                self._write_modes(mb.intra.modes, x, y)
            self.bw.ue(mb.intra.chroma)
            if not mb.luma.dc:
                self.bw.ue(CBP_TO_CODENUM_INTRA_NXN[pattern])
        else:
            assert mb.mv is not None
            self.bw.ue(0)
            self.bw.se(mb.mv[0] - decision.predictor[0])
            self.bw.se(mb.mv[1] - decision.predictor[1])
            self.bw.ue(CBP_TO_CODENUM_INTER[pattern])
        # Without a delta field the decoder keeps its previous QP for filtering.
        if pattern or mb.luma.dc:
            self.bw.se((qp - self.qp + 26) % 52 - 26)
            self.qp = qp

    def write(self, decision: Decision, x: int, y: int, qp: int) -> int:
        """Write one macroblock and return the reported bits, excluding skip runs."""
        if decision.skip:
            self.skipped += 1
            return 0
        bw, mb = self.bw, decision.mb
        if self.is_p:
            bw.ue(self.skipped)
            self.skipped = 0
        start = bw.length
        self._header(decision, x, y, qp)
        counts = self.counts[0]
        if mb.luma.dc:
            write_block(bw, mb.luma.dc, _context(counts, 4 * x, 4 * y))
        for k, (i, j) in enumerate(LUMA):
            row, col = 4 * y + i, 4 * x + j
            if mb.luma_pattern & (1 << (k // 4)):
                write_block(bw, mb.luma.blocks[k], _context(counts, col, row))
            counts[row][col] = mb.luma.counts[k]
        if mb.chroma_pattern:
            write_block(bw, mb.cb.dc, -1)
            write_block(bw, mb.cr.dc, -1)
        if mb.chroma_pattern == 2:
            for component, counts in zip((mb.cb, mb.cr), self.counts[1:], strict=True):
                for k, (i, j) in enumerate(CHROMA):
                    row, col = 2 * y + i, 2 * x + j
                    write_block(bw, component.blocks[k], _context(counts, col, row))
                    counts[row][col] = component.counts[k]
        return bw.length - start

    def finish(self) -> bytes:
        """Close a trailing skip run and align the slice to a byte boundary."""
        if self.skipped:
            self.bw.ue(self.skipped)
        return self.bw.finish()
