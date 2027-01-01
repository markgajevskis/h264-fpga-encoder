# Release notes

## 1.4.0 (2027-01-01)

This version encodes 1920x1080 at 30 pictures/s on a Kintex-7 at 175 MHz. At 1280x720 on an Artix-7 it needs 34 block
RAM tiles instead of 54.5, and about 300 LUTs less. Both top level modules keep their names, although they are no longer
limited to 720p.

**Larger pictures and other heights.** The height can be any even number from 34 to 8,688, and a picture can have 8,192
macroblocks instead of 4,096, counted with a whole last row. The width is a multiple of 32 from 64 to 2,016, as before.
If the height is not a multiple of 16, round `H_MBS` up and set the parameter `CROP_BOTTOM` to the number of lines that
this adds. Send only the lines of the picture. The encoder fills the last macroblock row with copies of the last line,
and the stream tells the decoder to cut them off.

For 1920x1080 set `W_MBS` = 120, `H_MBS` = 68, `CROP_BOTTOM` = 8 and `PIC1_BASE` = `28'h030_0000`, and leave
`PIC0_BASE` at 0. With the default `PIC1_BASE` the two picture banks would overlap. The memory needs 6,279,168 bytes
then. Section 8 of `USER_GUIDE.md` says which clock this size needs.

**Less block RAM.** The motion search keeps ten macroblock columns of the reference picture instead of 46 lines over
the full width. It finds the same vectors. In return a P picture at 1280x720 reads 81 % more beats from the external
memory, with about 18 times as many read commands.

**Model and bench.** The model takes the size without the added lines, for example `--size 1920x1080`, and `--recon`
writes that size, too. In Python, `SequenceResult.reconstruction` keeps the added lines, like the reference memory. The
bench can send the lines at the pace of a live source and limit how many reads and writes the memory takes at a time.
There is a fifth test vector, `crop_128x72`, and a test at the large size, `make -C sim test_1080p`.

**Corrected in the model.** `encode_sequence` copies the pictures of a generator. Before, the stream was wrong if the
generator filled the same arrays for every picture.

**To move from 1.3.0**, change nothing in your instance. The ports and parameters of both top level modules, their order
and their defaults are the same; `CROP_BOTTOM` comes last and is 0 by default. Modules inside the encoder have other
ports now. With the same input both top level modules give the same stream as in 1.3.0, byte for byte. The addresses in
the two picture banks and `filelist.f` are the same, too.

But check your memory, because the encoder uses it differently. The clocks in this table are those of `h264_enc_720p`
with a memory that does not pause:

| 1280x720, default addresses | 1.3.0 | 1.4.0 |
|---|---:|---:|
| Commands for a P picture | 263,520 | 361,120 |
| Read bursts among them | 5,760 | 103,360 |
| Beats per read burst | up to 16 | 1 or 2 |
| Read beats for a P picture | 86,400 | 156,800 |
| Writes of one beat for a picture | 257,760 | 257,760 |
| Reads in progress | 1 | up to 8 |
| Writes in progress | up to 8 | up to 16 |
| Slowest of three pictures, memory latency 100 clocks | 3,387,575 clocks | 2,418,540 clocks |
| The same with latency 30, but only one read at a time | 2,431,797 clocks | 4,012,098 clocks |

- The next read command can come while a read is in progress. A memory that cannot take another read must hold it back:
  with `m_axi_arready` low, or with `mem_cmd_ready` low while `mem_cmd_we` is 0.
- A memory that takes 8 reads and 16 writes at a time can answer later than before. With one read at a time
  `h264_enc_720p` slows down from a latency of about 15 clocks on and `h264_enc_720p_axi4` from about 20. At a latency
  of 30 clocks the slowest picture took longer than 1/30 s at 100 MHz with both. The interconnect in between counts,
  too. Section 7 of `USER_GUIDE.md` has more measurements.
- `h264_enc_720p` sends all commands one after the other. At 1280x720 and 30 P pictures/s these are 10.8 million a
  second, one every 9.2 clocks at 100 MHz on average. The memory must be faster than that to have time left for its
  pauses.
- In a Vivado block design, state 8 reads and 16 writes in progress at the AXI4 interface of your wrapper. Section 4 of
  `USER_GUIDE.md` has the attributes. Without them Vivado can build an interconnect for fewer accesses at a time, and
  that slows the encoder down.
- The functions `sps` and `encode_picture` of the model have one more argument, `crop_bottom`, at the end. Its default
  is 0. Give `encode_picture` the same value for every picture, because only the SPS carries it. The function now
  checks its planes: the luma must be whole macroblocks, Cb and Cr need half its width and height, and the reference
  must have the size of the source.
- Use another `BUILD` directory for the simulations than for 1.3.0, or run `make -C sim clean` with the same `BUILD`
  first. The files in the archive have the date of the release, so `make` could take a simulator built from 1.3.0 for up
  to date.
- If you call the test bench from scripts of your own: `make -C sim` gives ten results instead of eight, and the log
  files of `xsim.sh` have other names. The bench now refuses options and numbers in the `.txt` file that are not decimal
  numbers in their range, for example `+lat` above 1,000,000 or `+clk_ns=2e1`, and `+slverr` without the AXI4 port. It
  also fails if a file of the vector has more pictures than the `.txt` file says, or if a seeded fault never happens. It
  pauses in other clocks, so its numbers of clocks differ from those of 1.3.0.

### Tested

- **Simulation.** All five package vectors pass with both modules in Verilator 5.054 and in Vivado's simulator 2025.2.1,
  with the same number of clocks. Six sequences at 1920x1080 pass with both modules, too. With `h264_enc_720p` we also
  simulated twelve other picture sizes, pictures of 8,190 and 8,192 macroblocks, and 1,240 random sequences, 280 of them
  with a crop. For some of the random sequences a changed copy of the bench pulsed `rc_reset` at every IDR picture. Every
  stream and every reconstruction equals the model. FFmpeg decoded all of these streams to the same visible samples. The
  85 tests of single modules pass.
- **Netlist.** The five package vectors ran through the synthesised netlist of `h264_enc_720p` at 128x80 and 128x72 in
  Vivado's simulator, with the slowest pictures of the source code.
- **Placement and routing.** Both modules, alone in the device: 1280x720 at 100 MHz on an Artix-7 of speed grade -1,
  1920x1080 at 175 MHz on a Kintex-7 of speed grade -2.
- **Arty A7-100T, 1280x720.** `h264_enc_720p` encoded 30 pictures/s from a camera. We compared 60 pictures from each of
  two recordings of its colour bars with the model, and every byte is equal. Three camera recordings of 600, 60 and 60
  seconds, with targets of 4, 2 and 8 Mbit/s, decode without errors, and no picture is missing.
- **Genesys 2, 1920x1080 and 1280x720.** `h264_enc_720p_axi4` encoded pictures from the DDR3 of the board, sent at the
  pace of a live source: 5,358 pictures of 1920x1080 at 30 pictures/s and 9,120 of 1280x720 at 60 pictures/s, each time
  a clip of 20 pictures played forwards and backwards. No picture was late and no line had to wait. Every byte of the
  streams equals the model.
- **Model.** All 220 tests pass in Python 3.10 and 3.14. In 96 runs without a crop, over types of rate control, IDR
  periods, refresh and dropping, the streams and reconstructions are those of 1.3.0.

### Not tested

- No camera or other live source has fed the encoder at 1920x1080.
- `h264_enc_720p` has not run on the Genesys 2 and `h264_enc_720p_axi4` not on the Arty A7-100T.
- We decoded only with FFmpeg and did not use a conformance checker. The encoder does not enforce the limit of 3200 bits
  per macroblock. Section 1 of `USER_GUIDE.md` gives examples.
- We simulated only with Verilator and Vivado's simulator, and built the core only for Artix-7 and Kintex-7, with Vivado.

## 1.3.0 (2026-12-30)

This version improves rate control for streams with intra refresh, one IDR picture and no planned end. The target of
the IDR picture is four times the mean. Without periodic IDR pictures nothing made up for that, and the virtual buffer
could stay about half full. The host can now lower `set_p_target` for 96 P pictures after each IDR picture and so pay
the difference back. Section 6 of `USER_GUIDE.md` gives the rule, an example and measurements. The gain is room in the
buffer and less delay, not a better picture in general.

**The hardware is that of 1.2.0.** In the source files of the encoder only the version number in a comment differs.

The model follows the rule by itself in `encode_sequence` and on the command line when a bit rate is set, refresh is on
and the IDR period is 0, which is the default with refresh. In this case its streams can differ from those of
1.2.0. The command has no option to switch it off. In Python, `encode_pictures` with the list from `picture_requests`
keeps the P target you give it. The function `payback_settings` returns the lowered target for schedules of your own.
`rate_settings`, `picture_requests` and the four test vectors are as before.

**To move from 1.2.0**, there is nothing to connect. The rule is optional for a host. The inputs of the rate control
and the rate control itself are the same in 1.1.0 and 1.2.0, so it can be used there too.

### Tested

- **Hardware against 1.2.0.** We compared the source files as text and both top level modules after elaboration. They
  describe the same circuit, so its size, timing and test results hold for 1.3.0. Section 8 of `USER_GUIDE.md` has the
  figures. We did not repeat synthesis, placement and routing, the netlist simulation, the simulations of the hardware
  at 1280x720 and the colour bars on the board.
- **Changing rate settings.** 600 random sequences with 4,200 pictures went through `h264_enc_720p` at 64x48 and 96x48
  in simulation. Every picture request could carry other rate settings, also on P pictures and next to omitted
  pictures, some at the limits of the ports. Two more runs follow section 6: a second IDR picture while the count is
  running, and a rate that is halved and doubled again. Stream and reconstruction equal the model, and FFmpeg gives the
  same samples.
- **The rule in the model.** Section 6 of `USER_GUIDE.md` has the results of 20 runs at 1280x720.
- **Model against 1.2.0.** In 48 combinations of IDR period, refresh, bit rate and dropping with an offset, 40 streams
  are the same. The other 8 are those that the rule is for.
- **Repeated from 1.2.0**, all passed: the four package vectors in Verilator and in Vivado's simulator, latencies,
  pauses and resets, picture sizes, pairs of QP and offset, lost slices, the 56 tests of single modules.
- **On a board.** Two camera recordings of 60 seconds at 4 Mbit/s with the design of 1.2.0, one with the rule and one
  without. The board coded all 1,799 pictures of each. We cut off the last picture, because a recording can end inside
  it, and FFmpeg decoded the other 1,798 without errors. Section 6 of `USER_GUIDE.md` compares the two.

### Not tested

- `h264_enc_720p_axi4` has not run on a board.
- One pair of camera recordings with different starts does not show how much of the difference is due to the rule.
- We tested the rule with the hardware of this version only, not with 1.1.0.
- We decoded only with FFmpeg and did not use a conformance checker. The encoder does not enforce the limit of 3200 bits
  per macroblock. Section 1 of `USER_GUIDE.md` gives examples.
- We used only Verilator and Vivado's simulator and targeted only Artix-7.

## 1.2.0 (2026-12-29)

Both top level modules take a signed 5-bit input, `frame_chroma_qp_offset`. It sets one QP offset for Cb and Cr.
A negative value can preserve more colour detail. A positive value can save bits. The encoder applies the offset on
an IDR picture or at the start of a refresh cycle and ignores it on other pictures. Section 5 of `USER_GUIDE.md`
gives the limits and examples.

The model accepts `--chroma-qp-offset` on the command line and `chroma_qp_offset` in Python. A fourth test vector,
`chroma_128x80`, changes the offset on IDR pictures and at the start of a refresh cycle, has it limited at QP 10 and
filters edges between rows with different QPs. The bench and the scripts around it now refuse malformed vectors and runs
that check nothing.

**To move from 1.1.0**, connect `frame_chroma_qp_offset` or tie it to 0 for the behaviour of 1.1.0. Connect ports by name:
the port stands before `frame_drop`. A source list of your own needs `rtl/core/chroma_qp_pkg.sv`, at the place it has in
`filelist.f`. Change `qp` at least one clock before the next `frame_start`. This holds for 1.1.0 too, but its guide did not
say so. The model defaults to 0.

### Tested

For complete encoder runs in simulation we compared the stream and reconstruction with the reference model. FFmpeg
decoded every intact stream without errors and gave the samples of the model.

- **Against 1.1.0.** In 14 runs at 128x80 with `frame_chroma_qp_offset` = 0 we compared all outputs at every rising clock
  edge by digest. All digests and edge counts matched. Runs covered 187,000 to 789,000 edges, counting both clocks on
  AXI4. We varied latency and pauses and reset each module mid-picture in two of its seven runs.
- **Random sequences.** We ran 1,200 sequences with 5,135 pictures through `h264_enc_720p`, one at 64x1024 and the
  others at six sizes from 64x48 to 160x128. We varied the offset, slices, refresh, dropping, QP, rate settings and
  omitted pictures at random. Some sequences change `qp` and the offset together at an IDR picture.
- **QP and offset.** We ran 144 pairs of `qp` and offset with saturated colours, including values that the encoder limits.
- **The four package vectors.** Both top level modules passed in Verilator 5.054 (`make -C sim`) and Vivado's simulator
  2025.2.1 (`sim/xsim.sh`), with the same slowest picture in each corresponding run. In Verilator we also tried earliest
  memory answers after 1, 2, 21 and 301 clocks, each with `stall` = 0, 25 and 80.
- **Netlist.** The four package vectors ran through the synthesised netlist of `h264_enc_720p` at 128x80 in Vivado's
  simulator, with the slowest pictures of the source code.
- **Resets.** As for 1.1.0, we applied one-clock resets at 14 points per module during and after the headers of a P
  picture and near the end of output, and repeated the unequal-clock resets of 1.0.0, all with offset 0. We also applied
  resets of two clocks inside a PPS that carries an offset and while a picture with another offset waits.
- **Picture sizes.** At the nine sizes grouped in section 3 of `USER_GUIDE.md` besides 128x80 and 1280x720, we ran four
  pictures with one row per slice, one row of refresh, dropping and an offset, and three with these functions off.
- **1280x720.** We ran ten settings of two natural clips through `h264_enc_720p`: QP 10, 22 and 30 and rate control for
  4 Mbit/s, offsets -12, -6, 0 and 12, two of them with slices, refresh and dropping. Section 8 of `USER_GUIDE.md` gives
  the largest number of clocks.
- **Lost slices.** We removed one or two P slices from four model streams with offset 0, in five patterns each. FFmpeg can
  report corruption. It continued decoding and every sample matched again after the next complete refresh cycle.
- **Single modules.** The 56 tests (`make -C sim modules`) passed.
- **On a board.** Our 1280x720 camera design on an Arty A7-100T ran `h264_enc_720p`. We made two recordings of colour bars,
  one with constant QP and offset -6 and one with a target of 4 Mbit/s and offset 4. In each the first 60 pictures equal the
  model byte for byte. Two camera recordings of 60 seconds ran at a mean of 4.0 Mbit/s, one with offset -3 and one with
  offset 0. The board coded all 1,799 pictures of each, and FFmpeg decoded the recordings without errors.

### Not tested

- `h264_enc_720p_axi4` has not run on a board.
- We decoded only with FFmpeg and did not use a conformance checker. The encoder does not enforce the limit of 3200 bits
  per macroblock, and a negative offset makes a macroblock over this limit possible at higher QPs. Section 1 of
  `USER_GUIDE.md` gives examples.
- We did not remove slices from streams with an offset or lose a PPS that changes it.
- We used only Verilator and Vivado's simulator and targeted only Artix-7.

### Correction

The notes for 1.1.0 said that neither top level module had run on a board. That was wrong:
the board check of 1.1.0 ran `h264_enc_720p`. `h264_enc_720p_axi4` has not run on a board in any version.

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
- **Hardware.** An Arty A7-100T coded 1280x720 from a camera at 30 pictures/s with `h264_enc_720p`.
  The camera's colour bars: 60 pictures each with exactly the bytes of the model, at constant QP with the new functions
  off and on, and with rate control for 4 Mbit/s with them on. Live video with slices, refresh and dropping: 10 minutes
  at 4 Mbit/s and one minute at 2 Mbit/s, all 19,783 pictures of the camera coded. The means were 4.000 and 2.003 Mbit/s.
  FFmpeg decodes the recordings without an error. Behind an IDR picture of another recording, 128 joins at the start
  of a refresh cycle gave exact pictures after one cycle.
- **Vivado 2025.2.1.** Both top level modules met all timing constraints after placement and routing as in 1.0.0.
  `h264_enc_720p`: 18,697 LUTs, 18,253 flip-flops, 4 DSP blocks and 54.5 block RAM tiles.

### Not tested

- `h264_enc_720p_axi4` has not run on a board.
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
