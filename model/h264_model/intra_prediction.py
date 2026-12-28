# Copyright 2026 Mark Gajevskis
# SPDX-License-Identifier: Apache-2.0

"""Intra prediction for square luma and chroma blocks (H.264 clause 8.3)."""

from dataclasses import dataclass

import numpy as np


@dataclass
class Edges:
    """Samples around a macroblock, including the four samples above and to the right.

    Check above and beside first. Samples from a missing neighbour have no meaning.
    """

    top: np.ndarray
    left: np.ndarray
    corner: int
    above: bool
    beside: bool

    @classmethod
    def read(
        cls, plane: np.ndarray, left_plane: np.ndarray, x: int, y: int, size: int, slice_start: bool = False
    ) -> "Edges":
        """Select an independent left edge for mode selection or reconstruction."""
        return cls(
            plane[y - 1, x : x + size + 4],
            left_plane[y : y + size, x - 1],
            int(plane[y - 1, x - 1]),
            y > 0 and not slice_start,
            x > 0,
        )

    def luma(self, mode: int) -> np.ndarray:
        """Predict 16x16 luma vertically, horizontally or from the available mean."""
        if mode == 0:
            return np.tile(self.top[:16], (16, 1))
        if mode == 1:
            return np.tile(self.left[:, None], (1, 16))
        top = int(self.top[:16].sum()) if self.above else 0
        left = int(self.left.sum()) if self.beside else 0
        n = 16 * (int(self.above) + int(self.beside))
        return np.full((16, 16), (top + left + n // 2) // n if n else 128, dtype=np.int32)

    def chroma(self, mode: int) -> np.ndarray:
        """Predict 8x8 chroma. DC uses a separate mean for each quadrant."""
        if mode == 1:
            return np.tile(self.left[:, None], (1, 8))
        if mode == 2:
            return np.tile(self.top[:8], (8, 1))
        a, b = self.top[:8].reshape(2, 4).sum(axis=1, dtype=np.int32)
        c, d = self.left.reshape(2, 4).sum(axis=1, dtype=np.int32)
        if self.above and self.beside:
            values = [[(a + c + 4) >> 3, (b + 2) >> 2], [(d + 2) >> 2, (b + d + 4) >> 3]]
        elif self.above:
            values = [[(a + 2) >> 2, (b + 2) >> 2]] * 2
        elif self.beside:
            values = [[(c + 2) >> 2] * 2, [(d + 2) >> 2] * 2]
        else:
            values = [[128] * 2] * 2
        return np.array(values).repeat(4, axis=0).repeat(4, axis=1)

    def surround(self, block: np.ndarray) -> np.ndarray:
        """Add a one-sample border for the 4x4 prediction process."""
        samples = np.zeros((17, 21), dtype=np.int32)
        samples[1:, 1:17] = block
        samples[1:, 0] = self.left
        samples[0, 0] = self.corner
        samples[0, 1 : 1 + len(self.top)] = self.top
        if len(self.top) == 16:
            samples[0, 17:] = self.top[-1]
        return samples


def _weights(mode: int, x: int, y: int) -> np.ndarray:
    # The input vector runs up the left edge, through the corner at index 4,
    # then across the top. Each output is a weighted sum in quarter units.
    weights = np.zeros(13, dtype=np.int32)
    if mode == 0:
        weights[5 + x] = 4
    elif mode == 1:
        weights[3 - y] = 4
    elif mode == 3:
        i = 5 + x + y
        weights[i : i + 2] = 1, 2
        weights[min(i + 2, 12)] += 1
    elif mode == 4:
        i = 4 + x - y
        weights[i - 1 : i + 2] = 1, 2, 1
    elif mode in (5, 6):
        # Horizontal down reflects vertical right across the diagonal.
        z = 2 * x - y if mode == 5 else 2 * y - x
        direction = 1 if mode == 5 else -1
        if z >= 0 and z % 2 == 0:
            i = 4 + direction * (z // 2)
            weights[i] = weights[i + direction] = 2
        else:
            i = 4 + direction * ((z + 1) // 2 if z >= 0 else z + 1)
            weights[i - 1 : i + 2] = 1, 2, 1
    elif mode in (7, 8):
        z = 2 * x + y if mode == 7 else 2 * y + x
        for offset, w in enumerate((1, 2, 1) if z % 2 else (2, 2)):
            i = z // 2 + offset
            weights[5 + i if mode == 7 else max(0, 3 - i)] += w
    return weights


# Mode 2 (DC) depends on availability and is filled separately.
_WEIGHTS = np.array([[_weights(mode, x, y) for y in range(4) for x in range(4)] for mode in range(9)])


def predict4(samples: np.ndarray, above: np.ndarray, beside: np.ndarray) -> np.ndarray:
    """Evaluate all nine modes for a batch of 4x4 blocks, in mode number order."""
    result = ((samples @ _WEIGHTS.reshape(-1, 13).T + 2) >> 2).reshape(-1, 9, 16)
    top = samples[:, 5:9].sum(axis=1) * above
    left = samples[:, :4].sum(axis=1) * beside
    count = 4 * (above.astype(int) + beside)
    dc = np.where(count, (top + left + count // 2) // np.maximum(1, count), 128)
    result[:, 2, :] = dc[:, None]
    return result


def selected4(samples: np.ndarray, mode: int, above: bool, beside: bool) -> np.ndarray:
    """Rebuild the selected predictor using reconstructed neighbours."""
    if mode == 2:
        n = 4 * (int(above) + int(beside))
        total = int(samples[:4].sum()) * beside + int(samples[5:9].sum()) * above
        return np.full((4, 4), (total + n // 2) // n if n else 128)
    return ((_WEIGHTS[mode] @ samples + 2) >> 2).reshape(4, 4)
