# H.264 encoder for FPGAs

This SystemVerilog encoder runs at 1280x720 and 30 pictures/s from one 100 MHz clock on an Artix-7.
It uses 18,565 LUTs and 4 DSP blocks. On a Kintex-7 at 175 MHz it encodes 1920x1080 at 30 pictures/s.

- H.264 Constrained Baseline: IDR and P pictures, motion vectors in quarter samples, intra 4x4 and 16x16, CAVLC,
  deblocking filter.
- Constant QP, or rate control to a mean bit rate. One signed QP offset for Cb and Cr.
- Several slices and dropping of small coefficients per picture. For intra refresh, keep the row count fixed
  until the cycle ends or an IDR arrives.
- AXI4-Stream for the video and for the stream. An external memory holds two pictures; it is connected through a simple burst
  port or an AXI4 master.
- The width is a multiple of 32 from 64 to 2,016, the height an even number from 34 to 8,688. A picture can have at
  most 8,192 macroblocks, counted with a whole last row. At 1920x1080 the encoder fills this row and tells the decoder
  to cut off eight lines.
- No vendor primitives. We built the design for Artix-7 and Kintex-7. The AXI4 module ran at 1920x1080 and
  30 pictures/s on a Kintex-7 with a 175 MHz encoder clock and a 150 MHz memory clock.
- A reference model in Python writes the same bytes as the hardware. The test bench compares every byte of the stream and
  every sample of the reconstruction with it.

`USER_GUIDE.md` describes the ports, the control of the pictures, the rate control and the memory. `RELEASE_NOTES.md` says
what has been tested and what has not.

## Compared with a commercial core

| | This encoder | CAST H264-E-BPS (1) |
|---|---|---|
| Licence | Apache 2.0, with source code | commercial |
| LUTs | 18,565 | 16K |
| DSP blocks | 4 | 4 |
| Block RAMs (2) | 34.0 | 18 |
| Tool | Vivado 2025.2.1 | not stated |
| 1280x720, 30 pictures/s | on Artix-7 | on Artix-7 |
| 1920x1080, 30 pictures/s | on Kintex-7 at 175 MHz | on Kintex UltraScale, not on Artix-7 |
| Clocks per pixel (3) | 2.6 | 4 |
| Motion vectors | quarter samples, up to ±16 x ±4 samples before the refinement | quarter samples, -16 to +15.75 |
| Rate control, deblocking filter, skipped macroblocks | yes | yes |
| Intra refresh, several slices, coefficient thresholding | yes | yes, partly as options |
| Separate QP for chroma | one offset for Cb and Cr | yes |
| Interlaced video, several channels | no | yes, partly as options |
| Board use | Arty A7-100T and Genesys 2 (4) | "multiple times production proven" |

1. See the CAST [product page](https://www.cast-inc.com/compression/avc-hevc-video-compression/h264-e-bps), the
   data sheet for AMD devices and the
   [overview of the family](https://www.cast-inc.com/sites/default/files/pdfs/2024-02/cast_avc-family-brief.pdf), read on
   23 December 2026. The sizes are sample figures for the default configuration, without the device and the tool they were
   made with. This project has not measured them, and has not compared the picture quality. CAST and H264-E-BPS are names of
   CAST, Inc., which has no connection with this project.
2. Ours are tiles of 36 Kbit. CAST gives no unit, and 16 instead of 18 in another place of the data sheet.
   Our sizes are those for 1280x720 on the Artix-7. For 1920x1080 on the Kintex-7 the same module takes 18,792 LUTs,
   4 DSP blocks and 43.5 tiles.
3. Ours is the slowest of 20 simulated pictures at QP 30. CAST does not say how its figure was found. A lower number
   allows a slower clock.
4. The Arty A7-100T used the burst port of `h264_enc_720p`. On the Genesys 2 we ran `h264_enc_720p_axi4`
   at 1920x1080 with `clk` at 175 MHz and `axi_clk` at 150 MHz. The pictures came from DDR3, not from a camera.
   Every byte of the stream matched the model. Section 8 of the user guide gives the measurements.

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

**1. Simulate.** This needs Verilator 5 (tested: 5.054), GNU make and a C++ compiler, no Python. The path of this directory
must not contain spaces.

```sh
make -C sim
```

The test bench runs five vectors through each top level module. Four use 128x80. The first uses constant QP and
the second uses rate control. The third combines rate control, slices, refresh and dropping. The fourth varies
the chroma QP offset. The fifth uses 128x72 and tests cropping, with a fixed input pace on the native port.
The bench compares every stream byte and every reconstructed sample. Look for ten lines beginning with `TEST PASS`.
This takes a few minutes, mostly for the C++ compiler.

```
building native
TEST PASS .../cqp_128x80: 6 pictures, 5307 bytes, slowest picture ... clocks (AXI4 0, lat 20, stall 25, seed 1)
TEST PASS .../rc_128x80: 6 pictures, 4577 bytes, slowest picture ... clocks (AXI4 0, lat 20, stall 25, seed 1)
TEST PASS .../refresh_128x80: 7 pictures, 8922 bytes, slowest picture ... clocks (AXI4 0, lat 20, stall 25, seed 1)
TEST PASS .../chroma_128x80: 11 pictures, 62263 bytes, slowest picture ... clocks (AXI4 0, lat 20, stall 25, seed 1)
building axi4
TEST PASS .../cqp_128x80: 6 pictures, 5307 bytes, slowest picture ... clocks (AXI4 1, lat 20, stall 25, seed 1)
TEST PASS .../rc_128x80: 6 pictures, 4577 bytes, slowest picture ... clocks (AXI4 1, lat 20, stall 25, seed 1)
TEST PASS .../refresh_128x80: 7 pictures, 8922 bytes, slowest picture ... clocks (AXI4 1, lat 20, stall 25, seed 1)
TEST PASS .../chroma_128x80: 11 pictures, 62263 bytes, slowest picture ... clocks (AXI4 1, lat 20, stall 25, seed 1)
building crop_native
building crop_axi4
TEST PASS .../crop_128x72: 5 pictures, 4761 bytes, slowest picture ... clocks, longest wait of a line ... clocks (AXI4 0, lat 20, stall 25, seed 1)
TEST PASS .../crop_128x72: 5 pictures, 4761 bytes, slowest picture ... clocks (AXI4 1, lat 20, stall 25, seed 1)
```

`sim/Makefile` describes more targets and the options for memory latency and pauses, for example
`make -C sim LAT=60 STALL=50 SEED=7`. To simulate two 1920x1080 pictures on the native port, run
`make -C sim test_1080p`. It uses Python 3.10 or later and NumPy to make the vector first.

**2. Encode a video with the reference model.** This needs Python 3.10 or later.

```sh
python3 -m pip install ./model
h264-model --size 128x80 --qp 30 --idr-period 3 sim/vectors/cqp_128x80.yuv out.264
cmp out.264 sim/vectors/cqp_128x80.264
```

`cmp` prints nothing when the files match. Play the result with `ffplay out.264`. To prepare your own input, run
`ffmpeg -i in.mp4 -vf scale=1280:720 -pix_fmt yuv420p -f rawvideo in.yuv`.
Section 9 of the user guide describes the options and the Python interface.

**3. Synthesise.** This needs Vivado (tested: 2025.2.1).

```sh
vivado -mode batch -source syn/build.tcl
vivado -mode batch -source syn/build.tcl -tclargs route=1
vivado -mode batch -source syn/build.tcl -tclargs route=1 top=h264_enc_720p_axi4 axi_period=7.0
```

The first command synthesises the encoder alone for an `xc7a100tcsg324-1` at 100 MHz. The other two also place and route.
The third runs the AXI4 variant with a memory clock of 142.9 MHz. The last line gives the LUTs, flip-flops, DSP blocks,
block RAMs and slack. The top of the script lists the arguments for another device and clock.

For 1920x1080 on a Kintex-7 at 175 MHz we used these arguments in Vivado 2026.2.

```sh
vivado -mode batch -source syn/build.tcl -tclargs route=1 part=xc7k325tffg900-2 period=5.714 \
    "generics=W_MBS=120 H_MBS=68 CROP_BOTTOM=8 PIC1_BASE=28'h0300000"
```

For the AXI4 module add `top=h264_enc_720p_axi4 axi_period=6.667` for a 150 MHz memory clock.

**4. Connect it.** Add the files of `filelist.f` to your project and instantiate one of the two top level modules.
Supply the following.

- `clk` and `rst`, for the AXI4 variant also `axi_clk` and `axi_rst`. A reset of the encoder must reset the memory side, too.
- a request for every picture (`frame_start`), with its type and numbers. For refresh use the module in section 5
  of the user guide with `PERIOD` = 0 or a period longer than a refresh cycle.
- the samples on `s_*`, each chroma line between its two luma lines.
- a memory on `mem_*` or `m_axi_*` for two pictures. At 1280x720 each needs 1,382,400 bytes. With the default
  addresses they begin at 0 and at 2,097,152, so the memory needs 3,479,552 bytes.
  At 1920x1080 each bank needs 3,133,440 bytes, so with `PIC0_BASE` = 0 and `PIC1_BASE` = `28'h030_0000`
  the memory needs 6,279,168 bytes.
- a receiver for the bytes on `m_*`.

For a first stream at constant QP, tie `qp` to 30. Tie all `set_*` inputs, `frame_slice_rows`, `frame_refresh_rows`,
`frame_drop`, `frame_chroma_qp_offset`, `frame_gap`, `rc_reset` and `st_clear` to 0.

## Licence

Apache License 2.0, see `LICENSE`. Copyright 2026 Mark Gajevskis.

The licence covers the rights of the author. Techniques of the H.264 standard can be covered by patents of others in some
countries; `RELEASE_NOTES.md` has a note on this.
