# Copyright 2026 Mark Gajevskis
# SPDX-License-Identifier: Apache-2.0

"""Picture budgets and row QPs for the core's byte buffer.

The controller measures fullness after draining one picture interval.
Balance counts bytes above the picture targets, which differ for IDR and P.
The feedback gains, thresholds and QP steps are chosen by experiment.
"""

from dataclasses import dataclass, field
from numbers import Integral

BYTE_MAX = (1 << 24) - 1
BIT_MAX = (1 << 28) - 1
COUNTER_MAX = (1 << 16) - 1


@dataclass(frozen=True)
class RateSettings:
    """Byte counts and QP limits at the six rate control inputs."""

    mean: int
    p_target: int
    idr_target: int
    buf: int
    qp_min: int = 20
    qp_max: int = 44

    def __post_init__(self) -> None:
        for name in ("mean", "p_target", "idr_target", "buf", "qp_min", "qp_max"):
            value = getattr(self, name)
            limit = 63 if name in ("qp_min", "qp_max") else BYTE_MAX
            if not isinstance(value, Integral) or not 0 <= value <= limit:
                raise ValueError(f"{name} must be an integer from 0 to {limit}")

    def effective(self) -> "RateSettings":
        """Clip both QP limits to 20 through 51, giving the minimum priority."""
        low = min(51, max(20, int(self.qp_min)))
        high = min(51, max(low, int(self.qp_max)))
        return RateSettings(
            int(self.mean), int(self.p_target), int(self.idr_target), int(self.buf), low, high
        )


@dataclass
class _History:
    qp: int
    size: int
    overhead: int


@dataclass
class _Picture:
    is_idr: bool
    target: int
    budget_bits: int
    qp: int
    bits: list[int | None]
    rows: list[int] = field(default_factory=list)
    consumed: int = 0
    total: int = 0

    def through(self, count: int) -> int:
        """Accumulate the first count reports with 28-bit saturation."""
        while self.consumed < count:
            value = self.bits[self.consumed]
            if value is None:
                raise ValueError(f"report macroblock {self.consumed} first")
            self.total = min(BIT_MAX, self.total + value)
            self.consumed += 1
        return self.total


def _correction(target: int, size: int) -> int:
    # Larger errors require larger QP changes. Shifts truncate each term separately.
    for shift, step in ((2, 12), (1, 6)):
        if target < size >> shift:
            return step
        if target > size << shift:
            return -step
    if target < size - (size >> 2):
        return 3
    if target < size - (size >> 3):
        return 1
    if target > size + (size >> 2):
        return -2
    return -1 if target > size + (size >> 3) else 0


def _row_step(error: int, budget: int) -> int:
    if error > budget >> 1:
        return 2
    if error > budget >> 2:
        return 1
    # A nonnegative bit count cannot undershoot by more than the entire budget.
    return -1 if error < -(budget >> 1) else 0


class RateController:
    """Model rate control for a fixed size in macroblocks, including sizes below the hardware minimum."""

    def __init__(self, width_mbs: int, height_mbs: int) -> None:
        if any(not isinstance(n, Integral) or n < 1 for n in (width_mbs, height_mbs)):
            raise ValueError("width_mbs and height_mbs must be positive integers")
        self.width_mbs = int(width_mbs)
        self.height_mbs = int(height_mbs)
        self.count = self.width_mbs * self.height_mbs
        self.clear_counters()
        self.reset()

    def clear_counters(self) -> None:
        """Clear the high water mark and saturating event counters (st_clear)."""
        self.overflows = self.guard_rows = self.rows_at_max = self.highest_fullness = 0

    def reset(self) -> None:
        """Discard buffer contents and QP history, retaining status counters."""
        self.fullness = self.balance = 0
        self._history: dict[bool, _History] = {}
        self._picture: _Picture | None = None
        self._settings = RateSettings(0, 0, 0, 0)

    def leave_out(self, count: int) -> None:
        """Drain at the previous rate for up to 255 intervals without earning credit."""
        if self._picture is not None or not isinstance(count, Integral) or count < 0:
            raise ValueError("frame_gap must be nonnegative and between pictures")
        drain = min(255, count) * self._settings.mean
        self.fullness = max(0, self.fullness - drain)
        self.balance = max(min(0, self.balance), self.balance - drain)

    def start_picture(self, is_idr: bool, settings: RateSettings, qp: int) -> int:
        """Plan the picture and choose a slice QP from the last picture of each type."""
        if self._picture is not None:
            raise ValueError("end the current picture first")
        if not isinstance(settings, RateSettings) or not isinstance(qp, Integral) or not 0 <= qp <= 63:
            raise ValueError("provide RateSettings and an integer qp from 0 to 63")
        s = self._settings = settings.effective()
        self.balance = min(s.buf, max(-(s.buf >> 1), self.balance))
        target = s.idr_target if is_idr else s.p_target
        # Reserve half a target for fluctuations and retain at least one eighth.
        headroom = s.buf - self.fullness - (target >> 1)
        budget = max(target >> 3, min(headroom, 2 * target, target - (self.balance >> 2)))
        previous = self._history.get(is_idr)
        other = self._history.get(not is_idr)
        # Initial byte allowances for headers and unreported syntax are empirical.
        overhead = 64 if is_idr else 512
        if previous:
            overhead = previous.overhead
            qp = previous.qp + _correction(budget, previous.size)
        elif other:
            qp = other.qp
        if is_idr and other:
            qp = max(qp, other.qp)
        qp = max(s.qp_min, min(s.qp_max, qp))
        budget_bits = max(budget, (budget - overhead) * 8)
        self._picture = _Picture(is_idr, target, budget_bits, qp, [None] * self.count)
        return qp

    def row_qp(self, row: int) -> int:
        """Choose the next row QP with four macroblocks of reporting delay."""
        pic, s = self._picture, self._settings
        if pic is None or not isinstance(row, Integral) or row != len(pic.rows) or row >= self.height_mbs:
            raise ValueError("request rows in order from zero inside a picture")
        available = self.width_mbs * row - 4
        if available > 0:
            bits = pic.through(available)
            # The plan stores eight fractional bits per macroblock.
            plan = (pic.budget_bits << 8) // self.count
            step = _row_step(bits - ((available * plan) >> 8), pic.budget_bits)
            # Raise QP by four when less than a quarter of the buffer remains.
            if self.fullness + (bits >> 3) + (s.buf >> 2) > s.buf:
                step = 4
                self.guard_rows = min(COUNTER_MAX, self.guard_rows + 1)
            pic.qp = max(s.qp_min, min(s.qp_max, pic.qp + step))
        pic.rows.append(pic.qp)
        if pic.qp == s.qp_max:
            self.rows_at_max = min(COUNTER_MAX, self.rows_at_max + 1)
        return pic.qp

    def report_macroblock(self, index: int, bits: int) -> None:
        """Report header and residual bits together at the raster index."""
        pic = self._picture
        if pic is None or not isinstance(index, Integral) or not 0 <= index < self.count:
            raise ValueError(f"report index 0 to {self.count - 1} inside a picture")
        if not isinstance(bits, Integral) or bits < 0 or pic.bits[index] is not None:
            raise ValueError("report one nonnegative bit count per macroblock")
        pic.bits[index] = int(bits)

    def end_picture(self, byte_count: int) -> None:
        """Account for the complete Annex B picture, including parameter sets."""
        pic, s = self._picture, self._settings
        if (
            pic is None
            or len(pic.rows) != self.height_mbs
            or not isinstance(byte_count, Integral)
            or byte_count < 0
        ):
            raise ValueError("end a picture after all rows with a nonnegative byte count")
        size = min(BYTE_MAX, int(byte_count))
        overhead = max(0, size - (pic.through(self.count) >> 3))
        filled = self.fullness + size
        if filled > s.buf or size == BYTE_MAX:
            self.overflows = min(COUNTER_MAX, self.overflows + 1)
        self.fullness = min(BYTE_MAX, max(0, filled - s.mean))
        self.highest_fullness = max(self.highest_fullness, self.fullness)
        balance = self.balance + size - pic.target
        if not pic.is_idr and size < pic.target and max(pic.rows) == s.qp_min:
            balance = max(0, balance)
        self.balance = min(s.buf, max(-(s.buf >> 1), balance))
        average = (2 * sum(pic.rows) + self.height_mbs) // (2 * self.height_mbs)
        self._history[pic.is_idr] = _History(average, size, overhead)
        self._picture = None
