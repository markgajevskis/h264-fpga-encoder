# Copyright 2026 Mark Gajevskis
# SPDX-License-Identifier: Apache-2.0

"""Source-based intra mode selection and reconstructed prediction edges."""

from dataclasses import dataclass, field

import numpy as np

from .intra_prediction import Edges, predict4
from .rows import Row
from .scan import LUMA

Planes = tuple[np.ndarray, np.ndarray, np.ndarray]


@dataclass
class IntraChoice:
    """The best mode for each block size, with unweighted luma distortion."""

    modes: list[int]
    sad4: int
    mode16: int
    sad16: int
    chroma: int


@dataclass
class Position:
    """One macroblock and its position in the source and decoded pictures."""

    source: Planes
    decoded: Planes
    x: int
    y: int
    row: Row = field(default_factory=Row)
    chroma_qp_offset: int = 0

    def region(self, component: int) -> tuple[slice, slice]:
        """Locate the component in picture coordinates."""
        n = 16 if component == 0 else 8
        return slice(self.y * n, (self.y + 1) * n), slice(self.x * n, (self.x + 1) * n)

    def block(self, component: int) -> np.ndarray:
        """Return signed source samples for residual arithmetic."""
        return self.source[component][self.region(component)].astype(np.int32)

    def edges(self, component: int, preview: bool) -> Edges:
        """The preview sees source samples on the left and decoded samples above."""
        plane = self.decoded[component]
        n = 16 if component == 0 else 8
        left = self.source[component] if preview else plane
        return Edges.read(plane, left, self.x * n, self.y * n, n, self.row.slice_start)


_ROW, _COL = np.array(LUMA).T * 4
# A top-right sample outside the decoded part of the macroblock repeats the last top sample.
_RIGHT = np.arange(8) + _COL[:, None] + 1
for _index in (3, 7, 11, 13, 15):
    _RIGHT[_index, 4:] = _RIGHT[_index, 3]
RING_Y = np.column_stack((_ROW[:, None] + np.arange(4, 0, -1), np.tile(_ROW[:, None], (1, 9))))
RING_X = np.column_stack((np.tile(_COL[:, None], (1, 5)), _RIGHT))


def _choose4(block: np.ndarray, edges: Edges) -> tuple[list[int], int]:
    samples = edges.surround(block)[RING_Y, RING_X]
    above = (_ROW > 0) | edges.above
    beside = (_COL > 0) | edges.beside
    predictions = predict4(samples, above, beside)
    source = block.reshape(4, 4, 4, 4).transpose(0, 2, 1, 3)[_ROW // 4, _COL // 4].reshape(16, 1, 16)
    costs = np.abs(predictions - source).sum(axis=2)
    valid = np.stack(
        [above, beside, np.ones(16, bool), above, *([above & beside] * 3), above, beside], axis=1
    )
    costs[~valid] = 16 * 255 + 1
    return costs.argmin(axis=1).tolist(), int(costs.min(axis=1).sum())


def choose(position: Position) -> IntraChoice:
    """Minimise SAD, breaking ties by mode number and combining both chroma planes."""
    y, cb, cr = (position.block(i) for i in range(3))
    luma, u, v = (position.edges(i, True) for i in range(3))
    modes, sad4 = _choose4(y, luma)
    sad16, mode16 = min(
        (int(np.abs(y - luma.luma(m)).sum()), m)
        for m, valid in enumerate((luma.above, luma.beside, True))
        if valid
    )
    _, chroma = min(
        (int(np.abs(cb - u.chroma(m)).sum() + np.abs(cr - v.chroma(m)).sum()), m)
        for m, valid in enumerate((True, luma.beside, luma.above))
        if valid
    )
    return IntraChoice(modes, sad4, mode16, sad16, chroma)
