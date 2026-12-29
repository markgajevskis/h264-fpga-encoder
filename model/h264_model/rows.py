# Copyright 2026 Mark Gajevskis
# SPDX-License-Identifier: Apache-2.0

"""Slice boundaries and the moving band of intra macroblocks."""

from collections.abc import Iterator
from dataclasses import dataclass
from itertools import pairwise
from numbers import Integral


def check_rows(slice_rows: int, refresh_rows: int) -> None:
    """Both row counts have ten bits."""
    for name, value in (("slice_rows", slice_rows), ("refresh_rows", refresh_rows)):
        if not isinstance(value, Integral) or not 0 <= value <= 1023:
            raise ValueError(f"{name} must be an integer from 0 to 1023")


@dataclass(frozen=True)
class Row:
    slice_start: bool = False
    refresh: bool = False
    limit_mv: bool = False
    unfiltered_top: bool = False


class PictureRows:
    """An IDR or a P picture with refresh disabled has a band of length zero."""

    def __init__(self, height: int, slice_rows: int, refresh_rows: int, start: int) -> None:
        begin = start if refresh_rows else 0
        end = min(begin + refresh_rows, height)
        self.next_start = end if end < height else 0
        self.cycle_length = (height + refresh_rows - 1) // refresh_rows if refresh_rows and not begin else 0
        self.rows = []
        for y in range(height):
            below = y == end and end > 0
            self.rows.append(
                Row(
                    slice_start=y % (slice_rows or height) == 0 or below,
                    refresh=begin <= y < end,
                    limit_mv=y == begin - 1,
                    unfiltered_top=below,
                )
            )

    def carries_pps(self, is_p: bool) -> bool:
        """An IDR or the first P picture of a refresh cycle carries a PPS."""
        return not is_p or self.cycle_length > 0

    def slices(self) -> Iterator[range]:
        """An extra boundary leaves the regular spacing anchored at row zero."""
        starts = [y for y, row in enumerate(self.rows) if row.slice_start]
        for first, stop in pairwise([*starts, len(self.rows)]):
            yield range(first, stop)
