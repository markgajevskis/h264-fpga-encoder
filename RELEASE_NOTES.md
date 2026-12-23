# Release notes

## 1.0.0 (2026-12-23)

The first release. It contains:

- Two top level modules with a fixed configuration. Their parameters are the picture size and the memory addresses.
  `h264_enc_720p` has a burst port for the reference memory, `h264_enc_720p_axi4` an AXI4 master.
- The reference model in Python, with a command line for sequences, with constant QP and with rate control.
- A self-checking test bench in SystemVerilog alone, with test vectors for both top level modules.
- A build script for Vivado.

### Tested

In all runs, stream and reconstruction equal those of the reference model.

In simulation with Verilator 5.054:

- Both top level modules at 128x80 (`make -C sim`): a sequence with constant QP and one with rate control. The requests, the
  video, the reader of the stream and the memory pause at random; a reset interrupts the second sequence in the middle of a
  picture.
- The same two sequences through both modules with memories that answer after 1, 2, 21 and 301 clocks at the earliest, each
  with the pauses of the bench at `stall` = 0, 25 and 80. These ask for a pause in 0 %, about 27 % and about 82 % of the clocks,
  apart for the requests, the video, the reader of the stream and every channel of the memory.
- `h264_enc_720p` with two pictures of 1280x720 (`make -C sim test_720p`), and with three pictures at each of the nine other sizes
  that section 3 of `USER_GUIDE.md` lists for this, all with constant QP.
- `h264_enc_720p_axi4` with resets of one clock at 48 moments: at 24 with a memory clock ten times faster than the encoder
  clock, at 24 with one ten times slower.
- `h264_enc_720p` at 64x48 with three pictures of hard edges, each at the `qp` inputs 0, 3, 9, 10, 11, 51, 52 and 63.

In Vivado 2025.2.1:

- The two sequences of 128x80 through both top level modules in Vivado's simulator (`sim/xsim.sh`).
- Both top level modules synthesised, placed and routed with `syn/build.tcl` for the Artix-7 `xc7a100tcsg324-1`. All timing
  constraints are met with a `clk` of 100 MHz and an `axi_clk` of 142.9 MHz. The figures are in section 8 of `USER_GUIDE.md`.
- The two sequences of 128x80 through the synthesised netlist of `h264_enc_720p`.

FFmpeg decodes the streams without an error, to exactly the reconstruction of the model.

With the version before this release (see below):

- A second test bench, written independently from the user guide alone and not in the package: 1,000 pictures in 64
  runs, 34 with `h264_enc_720p` and 30 with `h264_enc_720p_axi4`, at five sizes from 64x48 to 192x112. 800 of the pictures
  have random content, QP, rate settings, left-out pictures, memory latencies and pauses.
- 1280x720: 20 pictures of a natural sequence at constant QP; pictures with the timing of a camera, at constant QP and with rate
  control.
- In hardware: the encoder without its top level module, in a board design that is not in the package. An Arty A7-100T codes
  1280x720 from a camera, 30 pictures/s, with a `clk` of 100 MHz and DDR3 memory behind the clock crossing of
  `h264_enc_720p_axi4`. The camera's colour bars at QP 30 and with rate control for 4 Mbit/s: 60 pictures each with exactly
  the bytes of the model. 13 minutes of live video at QP 30 and with rate control for 2, 4 and 8 Mbit/s: the encoder coded all
  23,382 pictures of the camera. The recordings hold 23,376 complete pictures, which FFmpeg decodes without an error. The
  means were 1.995, 3.986 and 7.986 Mbit/s.

**The version before this release** is the one that ran on the board. Its source text has other names, and options and logic that
this configuration does not use, but it behaves the same in every clock. This was checked in two ways:

- All outputs were compared in every clock of 12 simulation runs at 128x80: six for each top level module, 187,000 to 789,000
  clocks long, with different latencies and pauses, two of the six with a reset in the middle of a picture. There was no
  difference.
- A program compared the two versions after elaboration, operation by operation. Logic that can never act was taken out of the
  older version before. The two are equal except for two parts that are written anew. These were compared with their predecessors
  on their own: the predictor of the Intra 16x16 and chroma modes in 12 million clocks with random input, the logic for the
  available neighbours of a 4x4 block for every possible input.

One difference is intended and does not concern 1280x720: a very wide or very tall picture now gets a level that allows its width
and its height, not only its area. The highest level of the core is 5.1, so a height above 543 macroblocks is refused.

### Not tested

- The two top level modules themselves in hardware.
- Simulators other than Verilator and Vivado's.
- Devices other than Artix-7, and picture sizes that are not in the list of `USER_GUIDE.md`.

Known limits: section 1 of `USER_GUIDE.md`.

### Patents

Techniques of the H.264 standard are or were covered by patents of many companies. Many of these patents have expired, but
some are still in force in some countries, among them the United States. The licence of this project gives rights to the
work of its author only, not to patents of others. If you make, sell or operate products with this encoder, find out
whether you need a patent licence. This note is not legal advice.
