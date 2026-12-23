# Copyright 2026 Mark Gajevskis
# SPDX-License-Identifier: Apache-2.0

"""Block positions and coefficient scans (H.264 clauses 6.4 and 8.5)."""

import numpy as np

# (row, column) in forward scan order for coefficients and coding order for blocks.
# fmt: off
ZIGZAG_4X4 = (  # coefficients of a 4x4 block
    (0, 0), (0, 1), (1, 0), (2, 0),
    (1, 1), (0, 2), (0, 3), (1, 2),
    (2, 1), (3, 0), (3, 1), (2, 2),
    (1, 3), (2, 3), (3, 2), (3, 3),
)
LUMA = (  # 4x4 blocks of a macroblock
    (0, 0), (0, 1), (1, 0), (1, 1),
    (0, 2), (0, 3), (1, 2), (1, 3),
    (2, 0), (2, 1), (3, 0), (3, 1),
    (2, 2), (2, 3), (3, 2), (3, 3),
)
# fmt: on
CHROMA = ((0, 0), (0, 1), (1, 0), (1, 1))  # 4x4 blocks of a chroma plane
ZIGZAG = [4 * y + x for y, x in ZIGZAG_4X4]


def scan(blocks: np.ndarray, ac: bool = False) -> list[list[int]]:
    """Scan each 4x4 block, omitting DC when it has its own transform."""
    return blocks.reshape(-1, 16)[:, ZIGZAG[int(ac) :]].tolist()
