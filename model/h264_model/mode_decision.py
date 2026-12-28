# Copyright 2026 Mark Gajevskis
# SPDX-License-Identifier: Apache-2.0

"""Cost comparison for I and P slices and conversion to P_Skip."""

from dataclasses import dataclass

from .interpolation import Reference
from .intra_decision import Planes, Position, choose
from .macroblock import Macroblock, encode_inter, encode_intra
from .motion_search import WEIGHT, search
from .motion_vectors import ZERO, Vector, mvd_bits, predictors


@dataclass
class Decision:
    """The selected macroblock and the vector predictors needed by the syntax writer."""

    mb: Macroblock
    predictor: Vector = ZERO
    skip: bool = False


def intra(pos: Position, qp: int) -> Decision:
    """Charge 1024 SAD units for the extra 4x4 mode bits, chosen by experiment."""
    choice = choose(pos)
    return Decision(encode_intra(pos, choice, choice.sad4 + 1024 < choice.sad16, qp))


class InterDecision:
    """Keep distinct search and coding predictors throughout a P picture."""

    def __init__(self, reference: Planes, grid: list[list[Vector | None]], drop: bool = False) -> None:
        self.reference = reference
        self.luma = Reference(reference[0])
        self.grid = grid
        self.drop = drop
        self.searched = ZERO

    def decide(self, pos: Position, qp: int) -> Decision:
        """Prefer inter on a tie. Skip requires the inferred vector and no residual."""
        predictors_at_mb = predictors(self.grid, pos.x, pos.y, self.searched, pos.row.slice_start)
        x, y = pos.x * 16, pos.y * 16
        weight = WEIGHT[qp]
        mv, sad = search(self.luma, x, y, pos.block(0), predictors_at_mb.search, weight, pos.row.limit_mv)
        self.searched = mv
        if pos.row.refresh:
            return intra(pos, qp)
        choice = choose(pos)
        # Empirical bit charges cover the intra header and the 16 mode selections.
        cost4 = choice.sad4 + 88 * weight
        cost16 = choice.sad16 + 20 * weight
        inter_cost = sad + weight * mvd_bits(mv, predictors_at_mb.coded)
        if min(cost4, cost16) < inter_cost:
            return Decision(encode_intra(pos, choice, cost4 < cost16, qp))
        pred = self.luma.block(x, y, mv)
        mb = encode_inter(pos, qp, mv, pred, self.reference[1], self.reference[2], self.drop)
        skip = mv == predictors_at_mb.skip and not (mb.luma_pattern or mb.chroma_pattern)
        return Decision(mb, predictors_at_mb.coded, skip)
