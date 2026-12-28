# Release notes

## 1.1.0 (2026-12-28)

Both top level modules take three new inputs with each picture request.

- **Several slices in a picture** (`frame_slice_rows`). Each slice covers whole macroblock rows. After a loss the
  decoder can resume at the next slice. Errors can affect the lost rows, a few lines on either side through filtering
  and later pictures that refer to them, until refresh or an IDR renews the area.
- **Intra refresh** (`frame_refresh_rows`). A band of R intra rows moves down the P pictures after the initial IDR.
  Keep R constant until the cycle ends or an IDR arrives. Reducing R or turning refresh off early can invalidate
  the recovery point. Every positive R refreshes the picture. A decoder can join at a cycle start with a recovery
  message. This needs R at least `H_MBS` / 16 rounded up (3 at 1280x720). Longer cycles omit the message.
- **Dropping small coefficients** (`frame_drop`). The encoder clears sparse levels of magnitude one in inter luma
  blocks. Filtering and later predictions can change other samples too.

Section 5 of `USER_GUIDE.md` describes them, with measurements. Also new:

- Tests of single modules against expected results (`make -C sim modules`).
- A third test vector, `refresh_128x80`, which uses the three functions together with rate control.

**To move from 1.0.0**, connect the three inputs or tie them to 0 to select the behaviour of 1.0.0.
The new fields of `PictureRequest` and the new command line options default to 0.
The native module uses 49 more LUTs. DSP and block RAM counts stay the same.

### Tested

For complete encoder runs we compared the stream and reconstruction with the reference model. FFmpeg decoded intact
streams without errors and matched the model sample for sample. For cut or damaged streams we checked recovery.
The module tests compare individual outputs with expected values.

- **Against 1.0.0.** In 12 runs at 128x80 with all three inputs at 0, we compared all outputs at every rising clock
  edge by digest. All digests and edge counts matched. Runs covered 187,000 to 789,000 edges, counting both clocks
  on AXI4. We varied latency and pauses and reset each module mid-picture in two of its six runs.
- **Random sequences.** We ran 1,200 sequences with 3,304 pictures through `h264_enc_720p` at six sizes from 64x48
  to 160x128. We varied slices, refresh, dropping, QP, rate settings and omitted pictures at random.
- **The three package vectors.** Both top level modules took the same clock counts in Verilator 5.054
  (`make -C sim`) and Vivado's simulator 2025.2.1 (`sim/xsim.sh`) for each corresponding run. In Verilator we also
  tried earliest memory answers after 1, 2, 21 and 301 clocks, each with `stall` = 0, 25 and 80.
- **Netlist.** The three package vectors ran through the synthesised netlist of `h264_enc_720p` at 128x80 in Vivado's
  simulator, with the clock counts of the source code.
- **Resets.** We applied one-clock resets at 14 points per module during output of a P picture's parameter sets,
  SEI and slice headers and near the end of output. This stress test went below the native module's two-clock
  minimum. We also repeated the unequal-clock resets of 1.0.0.
- **Picture sizes.** At the nine sizes grouped in section 3 of `USER_GUIDE.md` besides 128x80 and 1280x720, we ran
  four pictures with one row per slice, one row of refresh and dropping, and three with these functions off.
- **1280x720.** We ran 20 pictures of one natural clip and 12 of another through `h264_enc_720p`. Settings included
  QP 24, 26 and 30 and rate control for 4 Mbit/s, slices of 1, 5 and 15 rows, refresh of 1 and 3 rows, dropping and
  runs with all three functions off. Section 8 of `USER_GUIDE.md` gives the measured maximum for one comparison.
- **Start in the middle.** In 22 model sequences with motion in all directions we started FFmpeg at each of two
  cycle starts without earlier pictures. With normal output settings it returned exactly the pictures from the
  advertised recovery point onwards. Every sample matched.
- **Lost slices.** We removed one or two P slices from each of 20 model streams. FFmpeg can report corruption.
  It continued decoding and every sample matched again after the next complete refresh cycle.
- **Single modules.** The 56 tests (`make -C sim modules`) detected faults we planted in the modules.
- **Hardware.** An Arty A7-100T coded 1280x720 from a camera at 30 pictures/s, as for 1.0.0, without a top level module.
  The camera's colour bars: 60 pictures each with exactly the bytes of the model, at constant QP with the new functions
  off and on, and with rate control for 4 Mbit/s with them on. Live video with slices, refresh and dropping: 10 minutes
  at 4 Mbit/s and one minute at 2 Mbit/s, all 19,783 pictures of the camera coded. The means were 4.000 and 2.003 Mbit/s.
  FFmpeg decodes the recordings without an error. Behind an IDR picture of another recording, 128 joins at the start
  of a refresh cycle gave exact pictures after one cycle.
- **Vivado 2025.2.1.** Both top level modules met all timing constraints after placement and routing as in 1.0.0.
  Section 8 of `USER_GUIDE.md` gives the figures.

### Not tested

- Neither top level module has run on a board. The board ran the encoder without them.
- We tested recovery messages only with FFmpeg.
- We used only Verilator and Vivado's simulator for both top level modules and targeted only Artix-7.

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

- Both top level modules at 128x80 (`make -C sim`): a sequence with constant QP and one with rate control. The
  requests, the video, the reader of the stream and the memory pause at random; a reset interrupts the second sequence
  in the middle of a picture.
- The same two sequences through both modules with memories that answer after 1, 2, 21 and 301 clocks at the earliest, each
  with the pauses of the bench at `stall` = 0, 25 and 80. The bench requested pauses in 0 %, about 27 % and about 82 %
  of clocks, independently for requests, video, the stream reader and each memory channel.
- `h264_enc_720p` with two pictures of 1280x720 (`make -C sim test_720p`) and three pictures at each of the nine
  additional sizes grouped in section 3 of `USER_GUIDE.md`, all at constant QP.
- `h264_enc_720p_axi4` with resets of one clock at 48 moments: at 24 with a memory clock ten times faster than the encoder
  clock, at 24 with one ten times slower.
- `h264_enc_720p` at 64x48 with three pictures of hard edges, each at the `qp` inputs 0, 3, 9, 10, 11, 51, 52 and 63.

In Vivado 2025.2.1:

- The two sequences of 128x80 through both top level modules in Vivado's simulator (`sim/xsim.sh`).
- Both top level modules synthesised, placed and routed with `syn/build.tcl` for the Artix-7 `xc7a100tcsg324-1`. All timing
  constraints were met with `clk` at 100 MHz and `axi_clk` at 142.9 MHz. The native module in 1.0.0 used
  18,648 LUTs, 18,076 flip-flops, 4 DSP blocks and 54½ block RAM tiles.
- The two sequences of 128x80 through the synthesised netlist of `h264_enc_720p`.

FFmpeg decodes the streams without an error, to exactly the reconstruction of the model.

We also tested the board build of the 1.0.0 encoder as follows.

- A second test bench, written independently from the user guide alone and not in the package: 1,000 pictures in 64
  runs, 34 with `h264_enc_720p` and 30 with `h264_enc_720p_axi4`, at five sizes from 64x48 to 192x112. 800 of the pictures
  have random content, QP, rate settings, left-out pictures, memory latencies and pauses.
- 1280x720: 20 pictures of a natural sequence at constant QP; pictures with the timing of a camera, at constant QP and with
  rate control.
- In hardware the board ran the 1.0.0 encoder without its top level module. The board design is separate from this
  package. An Arty A7-100T coded 1280x720 from a camera at 30 pictures/s with a `clk` of 100 MHz and DDR3 memory behind
  the clock crossing of `h264_enc_720p_axi4`. The camera's colour bars at QP 30 and with rate control for 4 Mbit/s: 60
  pictures each with exactly the bytes of the model. 13 minutes of live video at QP 30 and with rate control for 2, 4
  and 8 Mbit/s: the encoder coded all 23,382 pictures of the camera. The recordings hold 23,376 complete pictures,
  which FFmpeg decodes without an error. The means were 1.995, 3.986 and 7.986 Mbit/s.

**The board build** uses other names and includes options and logic that this configuration does not use.
We checked its behaviour against the packaged 1.0.0 encoder in two ways.

- All outputs were compared in every clock of 12 simulation runs at 128x80: six for each top level module, 187,000 to
  789,000 clocks long, with different latencies and pauses, two of the six with a reset in the middle of a picture.
  There was no difference.
- A program compared the two versions after elaboration, operation by operation. Logic that can never act was taken out of
  the older version before. We compared two rewritten parts separately with their predecessors.
  We tested the predictor of the Intra 16x16 and chroma modes in 12 million clocks with random input and the logic for the
  available neighbours of a 4x4 block for every possible input.

One difference is intended and does not concern 1280x720: a very wide or very tall picture now gets a level that allows its
width and its height, not only its area. The highest level of the core is 5.1, so a height above 543 macroblocks is refused.

### Not tested

- The two top level modules themselves in hardware.
- Simulators other than Verilator and Vivado's.
- Devices other than Artix-7 and picture sizes outside the 11 listed for the 1.0.0 simulations above.

Known limits: section 1 of `USER_GUIDE.md`.

### Patents

Techniques of the H.264 standard are or were covered by patents of many companies. Many of these patents have expired, but
some are still in force in some countries, among them the United States. The licence of this project gives rights to the
work of its author only, not to patents of others. If you make, sell or operate products with this encoder, find out
whether you need a patent licence. This note is not legal advice.
