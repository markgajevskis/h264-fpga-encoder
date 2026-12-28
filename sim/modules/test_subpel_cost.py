# Copyright 2026 Mark Gajevskis
# SPDX-License-Identifier: Apache-2.0

import cocotb
import numpy as np
from bench import check, clock, drive, pack, registered_reset, run, tick
from h264_model.interpolation import Reference
from h264_model.motion_search import WEIGHT, _finalists, search
from h264_model.motion_vectors import Vector, mvd_bits


def test_subpel_cost() -> None:
    run(__file__)


class Probes(Reference):
    """Record the candidates in the order the model visits them."""

    def __init__(self, luma: np.ndarray) -> None:
        super().__init__(luma)
        self.visits: list[tuple[Vector, np.ndarray]] = []

    def block(self, x: int, y: int, mv: Vector) -> np.ndarray:
        pixels = super().block(x, y, mv)
        self.visits.append((mv, pixels))
        return pixels


async def winner(dut: object, name: str, mv: Vector, late: bool) -> None:
    for delay in range(1, 40):
        await tick(dut)
        drive(dut, full_valid=0, ref_valid=0)
        if int(getattr(dut, name + "_valid").value):
            assert delay >= (2 if name == "pel" else 9)
            if late:
                assert delay == (2 if name == "pel" else 9)
            check(dut, **{name + "_mv_x": mv[0] & 65535, name + "_mv_y": mv[1] & 65535})
            return
    raise AssertionError(name)


@cocotb.test()
async def three_rounds(dut: object) -> None:
    rng = np.random.default_rng(974)
    await clock(dut)
    await registered_reset(dut)
    vertical = (-9, -8, -7, -5, -4, -1, 0, 1, 4)
    cases = 53
    for n in range(2 * cases):
        pixels = rng.integers(256, size=(32, 64))
        src = rng.integers(256, size=(16, 16))
        if n < 3:
            pixels.fill(255)
            src.fill(255 if n == 1 else 0)
        pred = [(-67, -19), (67, 19), (0, 0)][n % 3]
        weight = 0 if n == 1 else WEIGHT[n % 52]
        limit = n >= cases
        if limit and n - cases < len(vertical):
            src = Reference(pixels).block(24, 8, (0, vertical[n - cases]))
        ref = Probes(pixels)
        best, sad = search(ref, 24, 8, src, pred, weight, limit)
        # Each refinement has at least one coordinate off the preceding grid.
        scores = {mv: int(np.abs(p - src).sum()) + weight * mvd_bits(mv, pred) for mv, p in ref.visits}
        pel = min((v for v in scores if v[0] % 4 == v[1] % 4 == 0), key=scores.__getitem__)
        half = min((v for v in scores if v[0] % 2 == v[1] % 2 == 0), key=scores.__getitem__)
        # Supply all SADs to the hardware, including those the model skips.
        vectors = _finalists(ref, 24, 8, src)
        for (x, y), step in ((pel, 2), (half, 1)):
            vectors.extend(
                (x + dx, y + dy)
                for dy in (-step, 0, step)
                for dx in (-step, 0, step)
                if dx or dy
            )
        costs = [int(np.abs(ref.block(24, 8, mv) - src).sum()) for mv in vectors]

        drive(dut, mb_start=1, limit_mv=limit)
        await tick(dut)
        check(dut, pel_valid=0, half_valid=0, final_valid=0)
        late = n % 2 == 0
        drive(
            dut,
            mb_start=0,
            limit_mv=not limit,
            mvp_arm=1,
            lambda_arm=1,
            lambda_valid=late,
            mb_lambda=weight,
            mvp_x=pred[0],
            mvp_y=pred[1],
            list_final=1,
            list_dx=pack([x // 4 for x, _ in vectors[1:5]], 6),
            list_dy=pack([y // 4 for _, y in vectors[1:5]], 4),
        )
        for _ in range(16 if late else 1):
            await tick(dut)
        drive(dut, mvp_x=0, mvp_y=0)
        for i in range(5):
            drive(dut, full_valid=1, full_index=i, full_sad=costs[i], lambda_valid=late or i >= 3)
            if i < 4:
                await tick(dut)
                check(dut, pel_valid=0)
        await winner(dut, "pel", pel, late)
        for stage, name in enumerate(("half", "final")):
            for _ in range(18 if late else 0):
                await tick(dut)
                check(dut, **{name + "_valid": 0})
            begin = 5 + stage * 8
            drive(dut, ref_valid=1, ref_stage=stage, ref_sads=pack(costs[begin : begin + 8], 17))
            if n == 0:
                await tick(dut)
                drive(dut, ref_valid=0)
                await registered_reset(dut)
                check(dut, pel_valid=0, half_valid=0, final_valid=0)
                break
            await winner(dut, name, best if stage else half, late)
        if n:
            await tick(dut)
            check(dut, pel_valid=1, half_valid=1, final_valid=1, final_sad=sad)
