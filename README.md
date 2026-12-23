# H.264 encoder for FPGAs

A hardware video encoder in SystemVerilog: 1280x720 at 30 pictures/s from one 100 MHz clock, in 18,648 LUTs and 4 DSP blocks
of an Artix-7.

- H.264 Constrained Baseline: IDR and P pictures, motion vectors in quarter samples, intra 4x4 and 16x16, CAVLC, deblocking
  filter.
- Constant QP, or rate control to a mean bit rate.
- AXI4-Stream for the video and for the stream. An external memory holds two pictures; it is connected through a simple burst
  port or an AXI4 master.
- No vendor primitives. Built and tested for Artix-7; other devices have not been tried yet.
- A reference model in Python writes the same bytes as the hardware. The test bench compares every byte of the stream and every
  sample of the reconstruction with it.

`USER_GUIDE.md` describes the ports, the control of the pictures, the rate control and the memory. `RELEASE_NOTES.md` says what
has been tested and what has not.

## Compared with a commercial core

| | This encoder | CAST H264-E-BPS (1) |
|---|---|---|
| Licence | Apache 2.0, with source code | commercial |
| LUTs | 18,648 | 16K |
| DSP blocks | 4 | 4 |
| Block RAMs (2) | 54.5 | 18 |
| Tool | Vivado 2025.2.1 | not stated |
| 1280x720, 30 pictures/s | on Artix-7 | on Artix-7 |
| 1920x1080, 30 pictures/s | no | on Kintex UltraScale, not on Artix-7 |
| Clocks per pixel (3) | 2.6 | 4 |
| Motion vectors | quarter samples, up to ±16 x ±4 samples before the refinement | quarter samples, -16 to +15.75 |
| Rate control, deblocking filter, skipped macroblocks | yes | yes |
| Intra refresh, several slices, coefficient thresholding, separate QP for chroma, interlaced video, several channels | no | yes, partly as options |
| Proven in | one board design | "multiple times production proven" |

1. What CAST publishes on its [product page](https://www.cast-inc.com/compression/avc-hevc-video-compression/h264-e-bps), in the
   data sheet for AMD devices and in the
   [overview of the family](https://www.cast-inc.com/sites/default/files/pdfs/2024-02/cast_avc-family-brief.pdf), read on
   23 December 2026. The sizes are sample figures for the default configuration, without the device and the tool they were
   made with. This project has not measured them, and has not compared the picture quality. CAST and H264-E-BPS are names of
   CAST, Inc., which has no connection with this project.
2. Ours are tiles of 36 Kbit. CAST gives no unit, and 16 instead of 18 in another place of the data sheet.
3. Ours is the slowest of 20 simulated pictures at QP 30. A lower number allows a slower clock.

## Contents

| Path | Content |
|---|---|
| `USER_GUIDE.md` | Features and limits, ports, picture sequence, rate control, memory, speed and size, reference model. |
| `RELEASE_NOTES.md` | What this version contains, how it was tested, patents. |
| `rtl/top/` | The two top level modules: `h264_enc_720p` with a burst port for the memory, `h264_enc_720p_axi4` with an AXI4 master in a clock of its own. |
| `rtl/system/` | Picture control, video input, rate control, access to the reference memory, output buffer. |
| `rtl/core/` | Macroblock level: source samples, decision and reconstruction. |
| `rtl/intra/`, `rtl/inter/` | Intra prediction and its evaluation; motion search and motion vectors. |
| `rtl/residual/`, `rtl/entropy/`, `rtl/syntax/` | Transform and quantisation; CAVLC; headers and NAL units. |
| `rtl/deblock/` | Deblocking filter. |
| `filelist.f` | The source files in compile order, for simulators and for the build script. |
| `sim/` | Self-checking test bench in SystemVerilog with test vectors, for Verilator and for Vivado's simulator. |
| `syn/` | Build script for Vivado, constraints for the clock crossing of the AXI4 variant. |
| `model/` | Reference model in Python, with a command line. |

## Quick start

All commands start in this directory.

**1. Simulate.** This needs Verilator 5 (tested: 5.054), GNU make and a C++ compiler, no Python. The path of this directory must
not contain spaces.

```sh
make -C sim
```

It builds the test bench once for each top level module and runs two sequences of six pictures of 128x80 through each: one with
constant QP and one with rate control. On a laptop this takes two to five minutes, most of it for the C++ compiler. The bench
compares every byte of the stream and every sample of the reconstruction. The result is four lines that begin with
`TEST PASS`:

```
building native
TEST PASS .../sim/vectors/cqp_128x80: 6 pictures, 5307 bytes, slowest picture ... clocks (AXI4 0, lat 20, stall 25, seed 1)
TEST PASS .../sim/vectors/rc_128x80: 6 pictures, 4577 bytes, slowest picture ... clocks (AXI4 0, lat 20, stall 25, seed 1)
building axi4
TEST PASS .../sim/vectors/cqp_128x80: 6 pictures, 5307 bytes, slowest picture ... clocks (AXI4 1, lat 20, stall 25, seed 1)
TEST PASS .../sim/vectors/rc_128x80: 6 pictures, 4577 bytes, slowest picture ... clocks (AXI4 1, lat 20, stall 25, seed 1)
```

`sim/Makefile` describes more targets and the options for memory latency and pauses, for example
`make -C sim LAT=60 STALL=50 SEED=7`.

**2. Encode a video with the reference model.** This needs Python 3.10 or later.

```sh
python3 -m pip install ./model
h264-model --size 128x80 --qp 30 --idr-period 3 sim/vectors/cqp_128x80.yuv out.264
cmp out.264 sim/vectors/cqp_128x80.264
```

`cmp` prints nothing: the model writes the same file again with which the simulation has compared the hardware. A player such as
`ffplay out.264` shows it. For your own video, `ffmpeg -i in.mp4 -vf scale=1280:720 -pix_fmt yuv420p -f rawvideo in.yuv` writes
an input file. Section 9 of the user guide has the options and the interface for Python programs.

**3. Synthesise.** This needs Vivado (tested: 2025.2.1).

```sh
vivado -mode batch -source syn/build.tcl
vivado -mode batch -source syn/build.tcl -tclargs route=1
vivado -mode batch -source syn/build.tcl -tclargs route=1 top=h264_enc_720p_axi4 axi_period=7.0
```

The first command synthesises the encoder alone for an `xc7a100tcsg324-1` at 100 MHz. The others also place and route, the third
one the AXI4 variant with a memory clock of 142.9 MHz; they give the figures of this release. The last line of the output has the
LUTs, flip-flops, DSP blocks, block RAMs and slack. The top of the script lists the arguments for another device and clock.

**4. Connect it.** Add the files of `filelist.f` to your project and instantiate one of the two top level modules. A design has to
supply:

- `clk` and `rst`, for the AXI4 variant also `axi_clk` and `axi_rst`. A reset of the encoder must reset the memory side, too;
- a request for every picture (`frame_start`), with its type and numbers. Section 5 of the user guide has a module for this;
- the samples on `s_*`, each chroma line between its two luma lines;
- a memory on `mem_*` or `m_axi_*` for two pictures of 1,382,400 bytes. With the default addresses they begin at 0 and at
  2,097,152, so the memory needs 3,479,552 bytes;
- a receiver for the bytes on `m_*`.

Tie `set_cbr`, the other `set_*` inputs, `frame_gap`, `rc_reset` and `st_clear` to 0 and `qp` to 30 for a first stream
with constant QP.

## Licence

Apache License 2.0, see `LICENSE`. Copyright 2026 Mark Gajevskis.

The licence covers the rights of the author. Techniques of the H.264 standard can be covered by patents of others in some
countries; `RELEASE_NOTES.md` has a note on this.
