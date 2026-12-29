# Copyright 2026 Mark Gajevskis
# SPDX-License-Identifier: Apache-2.0

"""Quantised levels and decoder-side reconstruction (H.264 clauses 8.3 to 8.5)."""

from dataclasses import dataclass

import numpy as np

from .interpolation import chroma_block
from .intra_decision import RING_X, RING_Y, IntraChoice, Position
from .intra_prediction import selected4
from .motion_vectors import Vector
from .quantisation import chroma_qp, quantise, rescale, rescale_dc
from .scan import LUMA, scan
from .transform import forward, hadamard, inverse

BLOCK_LIMIT = 1
MB_LIMIT = 3


def drop_luma(levels: np.ndarray) -> None:
    """Clear sparse inter luma in place. The first two axes index 4x4 blocks in raster order."""
    quadrants = levels.reshape(2, 2, 2, 2, 4, 4).swapaxes(1, 2)
    axes = (2, 3, 4, 5)
    counts = np.count_nonzero(quadrants, axis=axes)
    large = np.any(np.abs(quadrants) > 1, axis=axes)
    remove = (counts <= BLOCK_LIMIT) & ~large
    quadrants[remove] = 0
    if not large.any() and counts[~remove].sum() <= MB_LIMIT:
        levels.fill(0)


@dataclass
class Component:
    """One reconstructed plane with blocks in coding order and levels in forward scan order."""

    decoded: np.ndarray
    blocks: list[list[int]]
    dc: list[int]
    counts: list[int]

    @classmethod
    def from_levels(cls, decoded: np.ndarray, levels: np.ndarray, dc: list[int]) -> "Component":
        """Group luma by 8x8 quadrant and keep chroma in raster order."""
        if len(decoded) == 16:
            levels = levels.reshape(16, 4, 4)[[4 * i + j for i, j in LUMA]]
        blocks = scan(levels, ac=bool(dc))
        return cls(decoded, blocks, dc, [len(b) - b.count(0) for b in blocks])


@dataclass
class Macroblock:
    """Residual syntax and prediction data for a single macroblock."""

    luma: Component
    cb: Component
    cr: Component
    intra: IntraChoice | None
    mv: Vector | None
    luma_pattern: int
    chroma_pattern: int

    @classmethod
    def assemble(
        cls, luma: Component, cb: Component, cr: Component, intra: IntraChoice | None, mv: Vector | None
    ) -> "Macroblock":
        """Derive coded block patterns from nonzero levels (clause 7.4.5)."""
        pattern = sum(1 << i for i in range(4) if any(luma.counts[4 * i : 4 * i + 4]))
        if luma.dc and pattern:
            pattern = 15
        chroma = 2 if any(cb.counts) or any(cr.counts) else int(any(cb.dc) or any(cr.dc))
        return cls(luma, cb, cr, intra, mv, pattern, chroma)


def _component(src: np.ndarray, pred: np.ndarray, qp: int, intra: bool, drop: bool = False) -> Component:
    n = len(src) // 4
    residual = (src - pred).reshape(n, 4, n, 4).swapaxes(1, 2)
    coeff = forward(residual)
    dc = []
    if n == 2 or intra:
        mixed = hadamard(coeff[:, :, 0, 0])
        if n == 4:
            mixed = (mixed + 1) >> 1
        dc_levels = quantise(mixed, qp, intra, dc=True)
        dc = scan(dc_levels)[0] if n == 4 else dc_levels.ravel().tolist()
        coeff[:, :, 0, 0] = 0
    levels = quantise(coeff, qp, intra)
    if drop and n == 4 and not intra:
        drop_luma(levels)
    scaled = rescale(levels, qp)
    if dc:
        scaled[:, :, 0, 0] = rescale_dc(hadamard(dc_levels), qp)
    decoded = inverse(scaled).swapaxes(1, 2).reshape(src.shape) + pred
    return Component.from_levels(decoded.clip(0, 255), levels, dc)


def _intra4(pos: Position, modes: list[int], qp: int) -> Component:
    src = pos.block(0)
    edges = pos.edges(0, False)
    scratch = edges.surround(src)
    levels = np.empty((4, 4, 4, 4), dtype=np.int32)
    for k, (i, j) in enumerate(LUMA):
        ring = scratch[RING_Y[k], RING_X[k]]
        pred = selected4(ring, modes[k], i > 0 or edges.above, j > 0 or edges.beside)
        y, x = i * 4, j * 4
        coeff = forward(src[y : y + 4, x : x + 4] - pred)
        levels[i, j] = quantise(coeff, qp, True)
        recon = inverse(rescale(levels[i, j], qp)) + pred
        scratch[y + 1 : y + 5, x + 1 : x + 5] = recon.clip(0, 255)
    return Component.from_levels(scratch[1:, 1:17], levels, [])


def encode_intra(pos: Position, choice: IntraChoice, use4: bool, qp: int) -> Macroblock:
    """Apply the preview modes to the reconstructed samples available in decoding order."""
    if use4:
        luma = _intra4(pos, choice.modes, qp)
    else:
        pred = pos.edges(0, False).luma(choice.mode16)
        luma = _component(pos.block(0), pred, qp, True)
    qpc = chroma_qp(qp, pos.chroma_qp_offset)
    cb, cr = (_component(pos.block(i), pos.edges(i, False).chroma(choice.chroma), qpc, True) for i in (1, 2))
    return Macroblock.assemble(luma, cb, cr, choice, None)


def encode_inter(
    pos: Position,
    qp: int,
    mv: Vector,
    pred: np.ndarray,
    cb_ref: np.ndarray,
    cr_ref: np.ndarray,
    drop: bool = False,
) -> Macroblock:
    """Encode P16x16 using the caller's luma prediction, which must match mv.

    Derive both chroma predictions from the same vector.
    """
    luma = _component(pos.block(0), pred, qp, False, drop)
    qpc = chroma_qp(qp, pos.chroma_qp_offset)
    cb, cr = (
        _component(pos.block(i), chroma_block(plane, pos.x * 8, pos.y * 8, mv), qpc, False)
        for i, plane in enumerate((cb_ref, cr_ref), 1)
    )
    return Macroblock.assemble(luma, cb, cr, None, mv)
