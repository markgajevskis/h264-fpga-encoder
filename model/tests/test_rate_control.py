# Copyright 2026 Mark Gajevskis
# SPDX-License-Identifier: Apache-2.0

"""Row timing, feedback, saturation and the two independent reset inputs."""

import pytest

from h264_model import RateSettings
from h264_model.rate_control import RateController


@pytest.mark.parametrize("name", ["mean", "p_target", "idr_target", "buf", "qp_min", "qp_max"])
def test_rate_port_limits(name: str) -> None:
    maximum = 63 if name.startswith("qp") else (1 << 24) - 1
    settings = {"mean": 0, "p_target": 0, "idr_target": 0, "buf": 0, "qp_min": 0, "qp_max": 0}
    settings[name] = maximum
    RateSettings(**settings)
    for value in (-1, maximum + 1):
        settings[name] = value
        with pytest.raises(ValueError, match=f"{name}.*{maximum}"):
            RateSettings(**settings)


def test_three_rows_with_four_macroblocks_of_delay() -> None:
    controller = RateController(6, 3)
    rate = RateSettings(100, 80, 240, 500, 20, 36)
    expected = [
        ([30, 30, 30, 30], 200, 60, 0, 0, 0),
        ([30, 30, 32, 34], 400, 280, 0, 0, 0),
        ([36, 36, 36, 36], 600, 500, 1, 2, 3),
        ([36, 36, 36, 36], 600, 360, 2, 4, 6),
        ([36, 36, 36, 36], 800, 500, 3, 6, 9),
    ]
    for i, want in enumerate(expected):
        controller.leave_out(2 if i == 3 else 0)
        qps = [controller.start_picture(i % 3 == 0, rate, 30)]
        for row in range(3):
            qps.append(controller.row_qp(row))
            for col in range(6):
                controller.report_macroblock(row * 6 + col, 120)
        controller.end_picture(300)
        assert (
            qps,
            controller.fullness,
            controller.balance,
            controller.overflows,
            controller.guard_rows,
            controller.rows_at_max,
        ) == want
    controller.reset()
    assert controller.balance == controller.fullness == 0
    assert controller.highest_fullness == 800
    assert controller.overflows == 3
    controller.clear_counters()
    assert (
        controller.highest_fullness
        == controller.overflows
        == controller.guard_rows
        == controller.rows_at_max
        == 0
    )


def test_gap_saturates_and_uses_the_previous_rate() -> None:
    controller = RateController(1, 1)
    controller.start_picture(True, RateSettings(1, 2, 3, 1000), 30)
    controller.row_qp(0)
    controller.report_macroblock(0, 0)
    controller.end_picture(500)
    controller.leave_out(300)
    assert (controller.fullness, controller.balance) == (244, 242)
    controller.leave_out(255)
    assert (controller.fullness, controller.balance) == (0, 0)


def test_saturation_and_reversed_qp_limits() -> None:
    rc = RateController(1, 1)
    rc.rows_at_max = rc.overflows = 65535
    assert rc.start_picture(True, RateSettings(20, 10, 40, 120, 38, 12), 30) == 38
    assert rc.row_qp(0) == 38
    rc.report_macroblock(0, 9)
    rc.end_picture(1 << 24)
    assert rc.rows_at_max == rc.overflows == 65535
    assert rc.fullness == (1 << 24) - 21


def test_missing_or_duplicate_reports() -> None:
    rc = RateController(1, 1)
    rc.start_picture(True, RateSettings(20, 10, 40, 120), 30)
    with pytest.raises(ValueError, match="in order"):
        rc.row_qp(1)
    rc.row_qp(0)
    with pytest.raises(ValueError, match="report macroblock 0"):
        rc.end_picture(20)
    rc.report_macroblock(0, 0)
    with pytest.raises(ValueError, match="one nonnegative"):
        rc.report_macroblock(0, 0)
