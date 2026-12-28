# Copyright 2026 Mark Gajevskis
# SPDX-License-Identifier: Apache-2.0

import cocotb
import numpy as np
from bench import check, clock, drive, pack, registered_reset, run, tick
from h264_model.interpolation import half_planes


def test_subpel_filters() -> None:
    run(__file__)


@cocotb.test()
async def six_taps(dut: object) -> None:
    rng = np.random.default_rng(413)
    await clock(dut)
    await registered_reset(dut)
    pending = {}
    for case in range(14):
        region = rng.integers(256, size=(22, 22))
        if case in (1, 2):
            region.fill(255 * (case - 1))
        if case == 3:
            region = (region > 127) * 255
        # G and h also use column 17. G and b also use row 17.
        planes = half_planes(np.pad(region, ((0, 1), (0, 1))))
        for cycle in range(96):
            row, phase = divmod(cycle, 4)
            x = 4 * phase
            drive(dut, rg_valid=row < 22)
            if row < 22:
                drive(dut, rg_phase=phase, rg_row=row, rg_bytes=pack(region[row, x : x + 10], 8))
                for name, plane, offset, delay in zip(
                    "gbhj", planes, (2, 2, 5, 5), (1, 4, 4, 7), strict=True
                ):
                    if offset <= row < (20 if offset == 2 else 22):
                        cols = list(range(x, x + 5))
                        if name in "gh" and phase == 3:
                            cols[0] = 17
                        pending[cycle + delay, name] = row - offset, phase, pack(plane[row - offset, cols], 8)
            if case == 0 and cycle == 53:
                drive(dut, rg_valid=0)
                await registered_reset(dut)
                pending.clear()
                break
            await tick(dut)
            for name in "gbhj":
                result = pending.pop((cycle + 1, name), None)
                check(dut, **{name + "_we": result is not None})
                if result:
                    r, p, data = result
                    check(dut, **{name + "_row": r, name + "_half": p, name + "_data": data})
        assert not pending
