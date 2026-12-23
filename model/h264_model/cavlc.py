# Copyright 2026 Mark Gajevskis
# SPDX-License-Identifier: Apache-2.0

"""Residual block coding in reverse scan order (H.264 clause 9.2)."""

from . import cavlc_tables as tables
from .bitstream import BitWriter


def _emit_level(
    bw: BitWriter, level: int, suffix_length: int, is_first_non_trailing_one: bool, trailing_ones: int
) -> None:
    if level == 0:
        raise ValueError("zero level passed to _emit_level")
    level_code = 2 * (abs(level) - 1) + int(level < 0)
    if is_first_non_trailing_one and trailing_ones < 3:
        level_code -= 2
    if suffix_length == 0:
        if level_code < 14:
            bw.write_bits(level_code + 1, 1)
        elif level_code < 30:
            bw.write_bits(15, 1)
            bw.write_bits(4, level_code - 14)
        else:
            bw.write_bits(16, 1)
            bw.write_bits(12, level_code - 30)
    else:
        threshold = 15 << suffix_length
        if level_code < threshold:
            level_prefix = level_code >> suffix_length
            level_suffix = level_code & (1 << suffix_length) - 1
            bw.write_bits(level_prefix + 1, 1)
            bw.write_bits(suffix_length, level_suffix)
        else:
            bw.write_bits(16, 1)
            bw.write_bits(12, level_code - threshold)


def _next_suffix_length(suffix_length: int, abs_level: int) -> int:
    if suffix_length == 0:
        suffix_length = 1
    if abs_level > 3 << suffix_length - 1 and suffix_length < 6:
        suffix_length += 1
    return suffix_length


def write_block(bw: BitWriter, levels: list[int], nc: int) -> None:
    """Code a block supplied in forward scan order, starting with the last nonzero level."""
    if len(levels) not in (4, 15, 16):
        raise ValueError("a block must have 4, 15 or 16 levels")
    rev = [(i, v) for i, v in enumerate(levels) if v][::-1]
    total = len(rev)
    trailing = 0
    for _, v in rev[:3]:
        if abs(v) != 1:
            break
        trailing += 1
    if len(levels) == 4:
        table = tables.COEFF_TOKEN_CHROMA_DC
    elif nc < 2:
        table = tables.COEFF_TOKEN_NC_LT_2
    elif nc < 4:
        table = tables.COEFF_TOKEN_NC_LT_4
    elif nc < 8:
        table = tables.COEFF_TOKEN_NC_LT_8
    else:
        table = tables.COEFF_TOKEN_NC_GE_8
    bw.write_bits(*table[total, trailing])
    if not total:
        return
    for _, v in rev[:trailing]:
        bw.write_bits(1, int(v < 0))
    suffix = int(total > 10 and trailing < 3)
    for k in range(trailing, total):
        v = rev[k][1]
        _emit_level(bw, v, suffix, k == trailing, trailing)
        suffix = _next_suffix_length(suffix, abs(v))
    zeros = rev[0][0] + 1 - total
    if total < len(levels):
        codes = tables.TOTAL_ZEROS_CHROMA_DC if len(levels) == 4 else tables.TOTAL_ZEROS_LUMA
        bw.write_bits(*codes[total, zeros])
    for k in range(total - 1):
        if not zeros:
            break
        run = rev[k][0] - rev[k + 1][0] - 1
        bw.write_bits(*tables.RUN_BEFORE[zeros if zeros <= 6 else "ge7", run])
        zeros -= run
