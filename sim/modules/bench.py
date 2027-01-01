# Copyright 2026 Mark Gajevskis
# SPDX-License-Identifier: Apache-2.0

"""Build one top from the public file list. Sample outputs between rising edges."""

import json
import os
import sys
from pathlib import Path
from random import Random
from typing import TYPE_CHECKING
from unittest.mock import patch
from xml.etree import ElementTree

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import FallingEdge, Timer
from cocotb_tools import runner

SEARCH_MODULES = (
    "subpel_ctrl",
    "subpel_fetch",
    "subpel_src",
    "subpel_window",
    "subpel_rotator",
    "subpel_filters",
    "subpel_sad_array",
    "subpel_sorter",
    "subpel_cost",
    "subpel_planes",
    "subpel_chroma",
    "subpel_pred_store",
)

# Python leaves the assert statements out when it optimises.
if not __debug__:
    raise RuntimeError("the module tests check with assert: run Python without -O and PYTHONOPTIMIZE")

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "model"))

if TYPE_CHECKING:
    import numpy as np
    from h264_model.bitstream import BitWriter
    from h264_model.macroblock_syntax import Slice
    from h264_model.mode_decision import Decision


def run(file: str, *dependencies: str, **parameters: int) -> None:
    test = Path(file).stem
    module = test.removeprefix("test_")
    names = {module, *dependencies}
    sources = [
        ROOT / line
        for line in (ROOT / "filelist.f").read_text().splitlines()
        if line.endswith(".sv") and Path(line).stem in names
    ]
    assert len(sources) == len(names)
    wrapper = Path(file).parent / "wrappers" / f"{module}_top.sv"
    top = module
    if wrapper.exists():
        sources.append(wrapper)
        top = wrapper.stem
    build = Path(os.environ.get("BUILD", ROOT / "sim/build")) / "modules" / module
    sim = runner.get_runner("verilator")
    if "JOBS" in os.environ:
        runner.MAX_PARALLEL_BUILD_JOBS = int(os.environ["JOBS"])
    flags = os.environ.get("MAKEFLAGS", "")
    # Makefile assignments take precedence over ordinary environment variables.
    for name in ("OPT_FAST", "OPT_GLOBAL"):
        if not any(flag.startswith(f"{name}=") for flag in flags.split()):
            flags += f" {name}=-O0"
    with patch.dict(os.environ, MAKEFLAGS=flags):
        sim.build(
            sources=sources,
            hdl_toplevel=top,
            parameters=parameters,
            build_dir=build,
            build_args=["--assert"],
            timescale=("1ns", "1ps"),
        )
    results = sim.test(
        hdl_toplevel=top, test_module=test, build_dir=build, extra_env={"PARAMETERS": json.dumps(parameters)}
    )
    # A filter leaves a skipped entry for each test it excludes.
    cases = [case for case in ElementTree.parse(results).iter("testcase") if case.find("skipped") is None]
    assert cases, f"No cocotb tests ran in {test}"
    for case in cases:
        assert case.find("failure") is None and case.find("error") is None, case.get("name")


def drive(dut: object, **inputs: int) -> None:
    for name, value in inputs.items():
        getattr(dut, name).value = int(value)


def check(dut: object, **outputs: int) -> None:
    for name, expected in outputs.items():
        actual = int(getattr(dut, name).value)
        assert actual == expected, f"{name}: got {actual}, expected {expected}"


async def tick(dut: object) -> None:
    await FallingEdge(dut.clk)


async def reset(dut: object) -> None:
    dut.rst.value = 1
    await tick(dut)
    dut.rst.value = 0


async def clock(dut: object) -> None:
    cocotb.start_soon(Clock(dut.clk, 10, unit="ns").start(start_high=False))
    await Timer(1, unit="ns")
    check(dut, **json.loads(os.environ["PARAMETERS"]))


async def start(dut: object) -> None:
    await clock(dut)
    await reset(dut)


def ready(rng: Random) -> int:
    return int(rng.randrange(4) != 0)


def bits(writer: "BitWriter") -> str:
    """Return all bits, including the pending part of the last byte."""
    tail = writer.length % 8
    return "".join(f"{byte:08b}" for byte in writer.data) + (f"{writer.pending:0{tail}b}" if tail else "")


def pack(values: list[int], width: int) -> int:
    return sum((int(value) % (1 << width)) << (i * width) for i, value in enumerate(values))


def header(decision: "Decision", syntax: "Slice", x: int, y: int, delta: int) -> tuple[dict[str, int], str]:
    """Prepare mode predictions at the input and encode the expected header with a copy of the model."""
    from copy import deepcopy

    from h264_model.scan import LUMA

    mb = decision.mb
    choice = mb.intra
    modes = choice.modes if choice else [2] * 16
    grid = deepcopy(syntax.modes)
    predictions = []
    for (i, j), mode in zip(LUMA, modes, strict=True):
        row, col = 4 * y + i, 4 * x + j
        predictions.append(min(grid[row - 1][col], grid[row][col - 1]) if row and col else 2)
        grid[row][col] = mode
    vx, vy = mb.mv or (0, 0)
    fields = {
        "mb_is_inxn": choice is not None and not mb.luma.dc,
        "mb_is_p16": choice is None and not decision.skip,
        "i16_mode": choice.mode16 if choice else 0,
        "chroma_mode": choice.chroma if choice else 0,
        "cbp_luma_ac": bool(mb.luma_pattern),
        "cbp_chroma": mb.chroma_pattern,
        "cbp_luma_4bits": mb.luma_pattern,
        "chosen_modes": pack(modes, 4),
        "pred_modes": pack(predictions, 4),
        "mb_qp_delta": delta,
        "mvd_x": vx - decision.predictor[0],
        "mvd_y": vy - decision.predictor[1],
    }
    if decision.skip:
        return fields, ""
    model = deepcopy(syntax)
    offset = model.bw.length
    model._header(decision, x, y, (model.qp + delta) % 52)
    return fields, bits(model.bw)[offset:]


async def rom(dut: object, payload: bytes, done: int, **fields: int) -> None:
    drive(dut, start=1, **fields)
    for cycle in range(1, done + 1):
        await tick(dut)
        drive(dut, start=0, **dict.fromkeys(fields, 0))
        check(dut, wr_valid=cycle <= len(payload), done=cycle == done)
        if cycle <= len(payload):
            check(dut, wr_data=payload[cycle - 1])


def lanes(port: object, values: list[int]) -> None:
    for i, value in enumerate(values):
        port[i].value = int(value)


def signed(port: object) -> list[int]:
    return [port[i].value.to_signed() for i in range(len(port))]


async def load_words(dut: object, bank: int, samples: list[int], scratch: list[int] | None = None) -> None:
    """Load a sample bank and optionally the reconstructed luma under the same addresses."""
    for addr in range(len(samples) // 4):
        word = slice(4 * addr, 4 * addr + 4)
        drive(dut, load_we=1, load_bank=bank, load_addr=addr, load_data=pack(samples[word], 8))
        if scratch is not None:
            drive(dut, scratch_we=1, scratch_addr=addr, scratch_data=pack(scratch[word], 8))
        await tick(dut)
    drive(dut, load_we=0, scratch_we=0)


def unsigned(port: object) -> list[int]:
    return [int(port[i].value) for i in range(len(port))]


async def registered_reset(dut: object) -> None:
    """Allow one clock for the reset register."""
    await reset(dut)
    await tick(dut)


def block_words(planes: tuple["np.ndarray", ...]) -> list[int]:
    """Pack a macroblock in block order with the first sample in the low byte."""
    from h264_model.scan import CHROMA, LUMA

    return [
        pack(plane[4 * i + r, 4 * j : 4 * j + 4], 8)
        for p, plane in enumerate(planes)
        for i, j in (CHROMA if p else LUMA)
        for r in range(4)
    ]


def sample(dut: object, *names: str) -> tuple[int, ...]:
    return tuple(int(getattr(dut, name).value) for name in names)


class Source:
    """Respond to paired luma and chroma reads and check the raster address sequence."""

    def __init__(self, planes: tuple["np.ndarray", ...], crop: int = 0) -> None:
        self.width = planes[0].shape[1] // 16
        self.height = planes[0].shape[0] - crop
        self.planes = planes
        if crop:
            import numpy as np

            self.planes = tuple(
                np.pad(p[:-n], ((0, n), (0, 0)), mode="edge")
                for p, n in zip(planes, (crop, crop // 2, crop // 2), strict=True)
            )
        self.count = 0

    def words(self, n: int) -> list[int]:
        y, x = divmod(n, self.width)
        words = []
        for plane, size in zip(self.planes, (16, 8, 8), strict=True):
            block = plane[y * size : (y + 1) * size, x * size : (x + 1) * size]
            words.extend(pack(word, 8) for word in block.reshape(-1, 4))
        return words

    async def step(self, dut: object) -> None:
        valid = int(dut.ry_valid.value)
        check(dut, rc_valid=valid)
        if self.count % 128:
            assert valid
        if valid:
            n, k = divmod(self.count, 128)
            y, x = divmod(n, self.width)
            row, col = divmod(k, 8)
            yr, yc = min(16 * y + row, self.height - 1), 16 * x + 2 * col
            cr, cc = min(8 * y + row % 8, self.height // 2 - 1), 8 * x + col
            check(dut, ry_addr=yr * 16 * self.width + yc, rc_addr=cr * 8 * self.width + cc, rc_is_cr=k >= 64)
            luma = pack(self.planes[0][yr, yc : yc + 2], 8)
            chroma = self.planes[1 + k // 64][cr, cc]
            self.count += 1
        await tick(dut)
        drive(dut, ry_data=luma if valid else 0, rc_data=chroma if valid else 0)
