# H.264 encoder: user guide

This guide describes the two top level modules, `h264_enc_720p` and `h264_enc_720p_axi4`, for
someone who connects them to a design. The names come from the default size of 1280x720.
All paths are relative to the directory of this file.

1. [What the encoder does](#1-what-the-encoder-does)
2. [Structure](#2-structure)
3. [Parameters](#3-parameters)
4. [Ports](#4-ports)
5. [Coding a sequence](#5-coding-a-sequence)
6. [Rate control](#6-rate-control)
7. [Reference memory](#7-reference-memory)
8. [Speed and resources](#8-speed-and-resources)
9. [Reference model](#9-reference-model)
10. [Verify an integration](#10-verify-an-integration)
11. [Faults and what to do](#11-faults-and-what-to-do)

## 1. What the encoder does

It takes progressive video, 4:2:0 with 8 bits per sample, and writes an H.264 byte stream (Annex B).

**Terms**

- An IDR picture starts a new sequence of references. A P picture can use the preceding coded picture.
- A macroblock covers 16x16 luma samples and the corresponding colour samples (chroma).
- QP controls quantisation. A higher QP usually saves bits and loses detail.
- A NAL unit carries one slice, a set of parameters or an extra message.
- SPS and PPS give the decoder the sequence and picture parameters. A recovery point SEI tells it when pictures become exact.
- PSNR measures how closely the decoded samples match the source. Higher values mean a smaller mean square error.

| Item | What is implemented |
|---|---|
| Profile and level | Constrained Baseline: `profile_idc` 66, `constraint_set0_flag` and `constraint_set1_flag` 1. Level 3.1 at 1280x720, Level 4.0 at 1920x1080. |
| Pictures | IDR and P. The user chooses the type of every picture. |
| Slices | A new slice every n macroblock rows. Zero disables these breaks. Refresh can add a break. |
| Intra refresh | In each P picture a band of up to R rows uses intra coding. Zero disables refresh. |
| Reference | One: the picture coded before. It is held in external memory. |
| P macroblocks | 16x16 with one motion vector, skipped, or intra. The choice between inter and intra compares costs. |
| Motion search | Whole samples from -16 to +16 horizontally and -4 to +4 vertically around the zero vector, then half and quarter samples. |
| Intra macroblocks | Intra 4x4 with all nine modes. Intra 16x16 with vertical, horizontal and DC. Chroma with DC, horizontal and vertical. |
| Transform and entropy coding | 4x4 transform, CAVLC. On request, isolated small coefficients of inter macroblocks are dropped. |
| Deblocking | In the loop, across slices except below a refreshed band. The alpha and beta offsets are 0. |
| Chroma QP | One offset for Cb and Cr, set with each PPS. See section 5. |
| Rate control | Per picture: constant QP, or a mean bit rate, for which the encoder chooses a QP for every macroblock row. |
| Parameter sets | One SPS and one PPS in front of every IDR picture and of every picture that starts a refresh cycle. |

Limits:

- Not implemented: B pictures, CABAC, 8x8 transform, interlace, plane prediction, inter partitions smaller than
  16x16, slices that begin inside a macroblock row.
- The width must be a multiple of 32 from 64 to 2016. There is no cropping on the right. The height must be even,
  from 34 to 8688 lines. Round the height up to a multiple of 16 to count macroblocks. A picture can have at most
  8,192 macroblocks. The SPS tells the decoder how many lines to cut off at the bottom.
- The stream carries no VUI: no picture rate, no colour description, no buffer model. A player must be told the
  picture rate, or it assumes one. The only SEI message is the
  recovery point of a refresh cycle. There are no access unit delimiters and no filler data.
- The SPS gives the lowest level from 1.1 on that allows the coded area, width and height. Check rates and sizes
  yourself. A higher rate can need a higher level.
  - At 352x288 the encoder signals Level 1.1, which allows 3000 macroblocks/s or about 7.6 pictures/s.
  - Level 3.1 allows 1280x720 at 30 pictures/s. Its limits for slice data (VCL) are 14 Mbit/s and a coded picture
    buffer of 1,750,000 bytes. At that size and rate, with evenly spaced pictures, the NAL units of each picture
    after the first may total at most 345,600 bytes (Annex A).
  - At 1920x1080 the encoder signals Level 4.0. It allows 245,760 macroblocks/s, about 30.1 pictures/s at 8,160
    macroblocks per picture. For Baseline the limits are 20 Mbit/s of VCL data and a coded picture buffer of
    25,000,000 bits (3,125,000 bytes). At 30 evenly spaced pictures/s the NAL units of each picture after the
    first may total at most 786,432 bytes (384 x 245,760 / 30 / 4, Annex A). The first picture may have 783,360
    (384 x 8,160 / 4), if the decoder takes it out of its buffer at the nominal time.
- To keep the picture order count in range, send an IDR at least every 2^30 coded pictures (414 days at 30 pictures/s).
- The minimum luma QP is 10 at constant QP and 20 with rate control. The encoder limits the chroma QP offset
  to keep the chroma QP at least 4. Lower values can produce levels too large for Baseline coefficient codes.
- Annex A allows at most 3200 bits per macroblock. The encoder neither checks this limit nor supports I_PCM.
  Black and white noise in all three planes exceeded the limit at QPs up to 22 with chroma QP offset 0, 24 with -3,
  25 with -6 and 27 with -12. With offset 0, the largest macroblock in the first two pictures of six 352x288 camera
  clips took 2524 bits at QP 10.
- Movement of more than about 16 samples horizontally or 4 samples vertically per picture is outside the search. Such
  areas cost more bits; many of their macroblocks become intra.
- One stream per instance. The picture size is fixed at synthesis.

## 2. Structure

```
              +--------------+    +---------------+    +--------------------+    +------------+
 s_* video -->| input buffer |--->| motion search |--->| macroblock engine: |--->| byte FIFO  |--> m_* stream
              | 40 luma      |    | (P pictures)  |    | mode decision,     |    | 4096 bytes |
              | lines        |    +---------------+    | transform, CAVLC,  |    +------------+
              +--------------+            ^            | NAL units          |
                                          |            +--------------------+
 frame_* --> picture sequencer            |               ^             |
 set_* ----> rate control ----------------|---------------+             v
                                          |          QP per row   +------------+
                                 +------------------+             | deblocking |
                                 | reference window |             | filter     |
                                 +------------------+             +------------+
                                          ^                             |
                                          | read                        | write
                                          +------- mem_* port <---------+
                                                       |
                                  h264_enc_720p_axi4:  +--> clock crossing --> m_axi_* master
```

`h264_enc_720p` has one clock and a simple burst port for the reference memory. `h264_enc_720p_axi4` is the same
encoder with an AXI4 master for the memory, in a clock of its own.

The external memory holds two reconstructed pictures and nothing else. The source picture does not go there: the encoder
has a buffer for 40 luma lines of it, with their chroma.

### Source files

`filelist.f` names all files, packages first. Every module and every package has a file of its own with the same name.
The comment at its head says what it does and how it is timed. In the order of the data:

| File | What it does |
|---|---|
| **`rtl/top`** | **The two top level modules** |
| `h264_enc_720p` | Checks the parameters and limits the QP around `enc_system`. |
| `h264_enc_720p_axi4` | The same encoder with the bridge to AXI4. |
| **`rtl/system`** | **Everything between the ports and the core** |
| `enc_system` | Connects the units of this directory with the core and the motion search, and starts the pictures. |
| `slice_rows`, `slice_rows_pkg` | Decides for every macroblock row whether it begins a slice and whether it is refreshed; keeps the position of the refresh. |
| `vid_in_strip_buffer`, `ring_ram` | Input buffer: a ring of 40 luma lines with their chroma. |
| `mb_row_gate` | Lets the core have a macroblock when the input lines around it are there. |
| `ref_window_cache` | Reference window: ten macroblock columns of the reference picture around the search, loaded in pairs. |
| `reg_slice2`, `recon_writer` | A register stage, then the writer: packs the filtered samples and sends them to the memory. |
| `rate_ctrl`, `rate_ctrl_segram` | Rate control: a small microprogram that chooses a QP for every macroblock row. |
| `mem_burst_arbiter` | One memory port for the reads and the writes. |
| `mem_burst_axi4`, `axi_async_fifo` | Bridge from the memory port to AXI4 and its clock. |
| `mem_burst_pkg` | Widths of the memory port. |
| `bs_out_axis` | Byte FIFO at the output. |
| **`rtl/core`** | **From macroblocks to NAL units** |
| `enc_core` | Limits and holds the offset. Writes headers and macroblocks. Contains the deblocking filter. |
| `mb_engine` | Macroblock engine. One part decides how to code a macroblock while the other codes and reconstructs the one before. |
| `mb_source_stream` | Four buffers for source macroblocks, for the core and the motion search. |
| `row_context` | What the next macroblock row needs: samples of the bottom lines, coefficient counts and modes. |
| `block_mapping_pkg` | Orders of blocks and coefficients. |
| `chroma_qp_pkg` | Maps luma QP plus offset to chroma QP for quantisation and deblocking. |
| **`rtl/inter`** | **Motion search and prediction** |
| `ref_mb_source_stream` | Runs the search ahead of the macroblock engine and holds the results of two macroblocks. |
| `p16_subpel_search` | The motion search. It consists of the units named `subpel_*`. |
| `subpel_ctrl` | Its schedule. |
| `subpel_src` | Luma of two source macroblocks: takes 4 samples per clock and gives a line of 16 per clock. |
| `subpel_fetch`, `subpel_window`, `subpel_rotator` | Read the search window, hold it, and align its lines to any horizontal position. |
| `subpel_sad_array`, `subpel_sorter` | Sums of absolute differences, first over every second line and column, and the best four whole-sample positions besides the zero vector. |
| `subpel_filters`, `subpel_planes` | Interpolated luma for the half and quarter samples around the best position. |
| `subpel_cost` | Compares the zero vector, these four and the positions around the best one: difference plus the cost of coding the vector. |
| `subpel_chroma`, `subpel_pred_store` | Interpolated chroma, and the memory for the finished prediction. |
| `inter_pred_store` | Hands the prediction to the macroblock engine. |
| `mv_context_pipe` | Predicted vectors, from the neighbouring macroblocks. |
| **`rtl/intra`** | **Intra prediction** |
| `eval_engine`, `eval_lanes` | Try all intra modes and compare the sums of absolute differences. Also give the prediction samples of the chosen Intra 4x4 mode. |
| `ring_builder` | The 13 samples around a 4x4 block. |
| `intra_predictor` | Prediction for the chosen Intra 16x16 and chroma modes. |
| **`rtl/residual`** | **Transform and quantisation** |
| `resid_stream` | Schedule of the forward and the inverse path. |
| `xform_rc` | 4x4 transform, its inverse, and the transforms of the DC coefficients. |
| `quant_lanes`, `quant_tables_pkg` | Four multipliers with the factors of every QP. |
| `qlevel_bank` | Two memories for quantised coefficients: one is filled while the other is coded. |
| **`rtl/entropy`** | **CAVLC** |
| `mb_entropy_coder` | Codes a macroblock: header, then the coefficients of its blocks. |
| `cavlc_block_gen` | Code words of one block. |
| `coeff_token_lut`, `total_zeros_lut`, `run_before_lut` | Its code tables. |
| `expgolomb_ue`, `expgolomb_se` | Exp-Golomb codes. |
| `cavlc_merge64`, `bit_chunker`, `bit_writer` | Pack code words into bytes. |
| **`rtl/syntax`** | **Headers** |
| `sps_rom` | Sequence parameters for the picture size. |
| `pps_rom` | Picture parameters including the initial luma QP and the chroma QP offset. |
| `slice_header_writer` | Slice header. |
| `mb_field_ser` | Macroblock header. |
| `nal_packetizer` | Emulation prevention bytes. |
| **`rtl/deblock`** | **Deblocking filter** |
| `deblock_engine` | Connects the units of the filter. |
| `deblock_stream` | Its buffers: two macroblocks and the bottom lines of the row above. |
| `deblock_filter_ctrl` | Order of the edges, and which samples are final. |
| `deblock_edge_pipe` | Filters one line across an edge per clock. |

Frequent parts of signal names: `_q` at the end mostly for a register or a wire straight from one, `_c` for a
combinational signal, `_s1`, `_s2` and so on for the stages of a pipeline. In the deblocking filter `p` and `q` are the
two sides of an edge. `i4`, `i16` and `p16` stand for Intra 4x4, Intra 16x16 and inter 16x16; `inxn` is Intra 4x4 too,
after the name `I_NxN` of this macroblock type in the standard.

## 3. Parameters

Both top level modules have the same five parameters.

| Parameter | Default | Meaning |
|---|---:|---|
| `W_MBS` | 80 | Picture width / 16. Even, 4 to 126. |
| `H_MBS` | 45 | Picture height / 16, rounded up. 3 to 543. `W_MBS` x `H_MBS` is at most 8,192. |
| `PIC0_BASE` | `28'h000_0000` | Byte address of the first picture bank, a multiple of 16. |
| `PIC1_BASE` | `28'h020_0000` | Byte address of the second bank, a multiple of 16. A bank has 384 x `W_MBS` x `H_MBS` bytes. The banks must not overlap, and each must end within the 28-bit address range. With both defaults the memory needs 3,479,552 bytes at 1280x720. |
| `CROP_BOTTOM` | 0 | Luma lines below the picture in the last macroblock row. Even, 0 to 14. |

For 1920x1080 set `W_MBS` = 120, `H_MBS` = 68 and `CROP_BOTTOM` = 8. Leave `PIC0_BASE` at 0 and set
`PIC1_BASE` to `28'h030_0000`, for example. The default addresses would make the banks overlap (section 7).

A value outside these rules stops the elaboration with a message. In Verilator the message is a warning
(`USERFATAL`) that stops it. With `-Wno-fatal` some wrong values stop Verilator with another error, and others pass
with the warning only. If you use this option, add `-Werror-USERFATAL` as `sim/Makefile` does. A value with more bits
than its parameter has is cut before the check, for example a base address to 28 bits, and only some tools warn about
that.

Everything else is fixed: the coding tools of section 1 and the internal architecture.

We simulated 1280x720, 128x80 and 128x72.

We simulated twelve more sizes with `h264_enc_720p`: three pictures without extra slices, refresh, dropping or a chroma
QP offset, and four with one slice per row, one row of refresh, dropping and an offset. The sizes were 64x48, 64x544,
2016x48, 256x80, 128x160, 256x160, 320x112, 352x288, 640x480, 64x34, 2016x46 and 640x360.
The last three cut off 14, 2 and 8 lines, respectively.

At 1920x1080 we ran six sequences of two to five pictures each through both modules. They included one slice
per row, slices of seven rows with refresh down to the short last row, rate control at 8 Mbit/s with all options,
a single skip run across a picture, and random samples, once at QP 10 (4.3 MB per picture) and once with rate
control. With `h264_enc_720p` we also ran two pictures each at 2016x1040 (8,190 macroblocks), 256x8178 (8,192
macroblocks, 14 lines cut off) and 256x8192. The second picture at 256x8192 was a single run of 8,192 skipped
macroblocks. The streams and reconstructions matched the model. FFmpeg gave the expected picture sizes and the
visible samples of the model.

The random sequences ran with `h264_enc_720p`, too. They used 64x48, 64x64, 96x48, 96x80, 128x80 and 160x128, and one
of them 64x1024.
More random sequences used heights that are not a multiple of 16: 64x34 to 64x46 and 96x66 to 96x78 in steps
of two lines, so every `CROP_BOTTOM` from 2 to 14 at two coded sizes.

## 4. Ports

Except for asynchronous reset assertion on the AXI4 variant, the encoder samples inputs on rising clock edges.
A transfer takes place when valid and ready are both high at that edge. The sender holds valid and its data until then.

The tables group the ports by function. The modules declare them in another order, so connect them by name.

### Clock and reset

| Port | Direction | Bits | Meaning |
|---|---|---:|---|
| `clk` | in | 1 | Clock of the encoder and of every port except `m_axi_*`. |
| `rst` | in | 1 | Active high. Synchronous to `clk` on the native module. On the AXI4 module either reset acts at once and ends synchronously in each clock domain. |
| `axi_clk` | in | 1 | AXI4 variant only: clock of `m_axi_*`. It may have any relation to `clk`. |
| `axi_rst` | in | 1 | AXI4 only. Active high, with the same effect and timing as `rst` on this module. |

- A reset ends every picture in progress. Discard the part of its stream that has already left, and start again with an
  IDR picture.
- Reset the memory side together with the encoder, with the AXI4 variant also an interconnect in between. The encoder does
  not finish accepted transactions, and an answer to an access from before the reset must not arrive after it.
- `h264_enc_720p`: hold `rst` for at least two rising edges of `clk`. `frame_ready` can be high during
  reset: keep `frame_start` low until the reset has ended.
- `h264_enc_720p_axi4`: either reset resets the encoder and both sides of the clock crossing. A pulse of one clock is
  enough. `frame_ready`, `s_tready` and all valid and ready outputs of `m_axi_*` go low at once, without a clock edge.
  `m_tvalid` and the status outputs, except five values of the rate control, follow with the next rising edge of `clk`.
  After both inputs are low, each clock domain leaves the reset with its second rising edge, and the third one is the
  first at which it takes something. In a simulation these resets need a rising edge: start them low and raise them
  after a moment.
- No output tells that the encoder has been reset. Reset your own logic on `clk` with it. A pulse of `axi_rst` can be
  shorter than a period of `clk`: a flip-flop that only samples it can miss it, and your logic then goes on with a
  sequence that the encoder has forgotten.

### Picture control

| Port | Direction | Bits | Meaning |
|---|---|---:|---|
| `frame_start` | in | 1 | Valid: code one picture. |
| `frame_ready` | out | 1 | Ready: the request is taken. One request can wait while a picture is coded. |
| `frame_is_p` | in | 1 | 0: IDR picture. 1: P picture, predicted from the picture before. |
| `frame_num` | in | 4 | 0 on IDR, then increment modulo 16 for each accepted P picture. Leave it unchanged for omitted source pictures. |
| `idr_pic_id` | in | 4 | For an IDR picture: a number that differs from that of the IDR picture before. |
| `frame_slice_rows` | in | 10 | Macroblock rows in a slice. 0, or `H_MBS` and more: one slice per picture, two if a refresh ends inside it. |
| `frame_refresh_rows` | in | 10 | Rows to refresh per P picture (R). Keep R constant until the cycle ends or an IDR arrives. Zero disables refresh and abandons any cycle. IDR pictures ignore R. |
| `frame_drop` | in | 1 | P picture: 1 drops small luma coefficients of inter macroblocks. Ignored for an IDR picture. |
| `frame_chroma_qp_offset` | in | 5, signed | Offset for Cb and Cr, applied with a PPS and limited to -12 to 12, for a `qp` below 16 to 4 - `qp` and more. Tie to `5'sd0` if unused. See section 5. |
| `qp` | in | 6 | 10 to 51: the constant QP. A value below 10 acts as 10, one above 51 as 51. With rate control the QP at a start, section 6. |

All of them except `qp` are taken with the request. The encoder reads `qp` while it codes the picture. Change `qp` only when
all requested pictures are complete, stream and memory, and at least one clock before the next `frame_start`. Make that
picture an IDR picture, because the PPS contains the value too.

### Rate control

| Port | Direction | Bits | Meaning |
|---|---|---:|---|
| `set_cbr` | in | 1 | 0: the picture has the constant QP `qp`. 1: it is coded with rate control. |
| `set_mean` | in | 24 | Bytes per source picture at the target rate. |
| `set_p_target` | in | 24 | Bytes planned for a P picture. |
| `set_idr_target` | in | 24 | Bytes planned for an IDR picture. |
| `set_buf` | in | 24 | Size of the virtual buffer in bytes. |
| `set_qp_min`, `set_qp_max` | in | 6 | Lowest and highest QP. A value below 20 acts as 20, one above 51 as 51. A maximum below the minimum acts as the minimum. |
| `frame_gap` | in | 8 | Number of source pictures left out since the request before; 255 for more. The rate control takes the `set_mean` of that request for each of them. If it starts anew with this picture, it ignores the number. |
| `rc_reset` | in | 1 | Pulse: the next requested picture starts the rate control anew. |
| `st_clear` | in | 1 | Pulse: sets the three counters and `st_f_hwm` to 0. If a picture updates `st_f_hwm` in the same clock, the update wins. |

`set_*` and `frame_gap` are taken with the request, so every picture can have its own. For a picture with
`set_cbr` = 0 the others have no effect; drive them to 0. A pulse of `rc_reset` counts for the next request, or for the one
taken in the same clock. Section 6 tells how to choose the values.

### Video in (AXI4-Stream)

| Port | Direction | Bits | Meaning |
|---|---|---:|---|
| `s_tvalid` | in | 1 | Valid. |
| `s_tready` | out | 1 | Ready. |
| `s_tdata` | in | 16 | Two samples, the first one in bits 7:0. |
| `s_tuser` | in | 1 | High on the first beat of a picture and on no other. |
| `s_tlast` | in | 1 | High on the last beat of every line, luma and chroma. |

The lines come in the order Y0, C0, Y1, Y2, C1, Y3, Y4, C2, Y5 and so on. The chroma line that belongs to a pair of luma
lines comes between the two. A luma line has the beats `{Y[1], Y[0]}`, `{Y[3], Y[2]}` and so on, a chroma line
`{Cr[0], Cb[0]}`, `{Cr[1], Cb[1]}` and so on. Every line has width / 2 beats.
In a stored NV12 or I420 picture all chroma follows the last luma line.

Send only the lines of the picture. For L = 16 x `H_MBS` - `CROP_BOTTOM` send L luma lines and L / 2 interleaved
chroma lines. That makes 3 x L x width / 4 beats. End the last luma line with `s_tlast` as usual.

| Picture | Luma lines | Chroma lines | Beats per line | Beats per picture |
|---|---:|---:|---:|---:|
| 1280x720 | 720 | 360 | 640 | 691,200 |
| 1920x1080 | 1080 | 540 | 960 | 1,555,200 |

The encoder repeats the last line of each plane to fill the last macroblock row. At 1920x1080 it adds eight
luma lines and four lines each of Cb and Cr. For a nonzero `CROP_BOTTOM` the SPS sets `frame_crop_bottom_offset`
to `CROP_BOTTOM` / 2, here 4. The decoder cuts off these lines before display.

The encoder compares `s_tuser` and `s_tlast` with its own count. A difference sets `fault_vec[0]`. The encoder does not find
the start of a picture again by itself: reset it.

### Byte stream out (AXI4-Stream)

| Port | Direction | Bits | Meaning |
|---|---|---:|---|
| `m_tvalid` | out | 1 | Valid. |
| `m_tready` | in | 1 | Ready. |
| `m_tdata` | out | 8 | The next byte of the stream. |
| `m_tlast` | out | 1 | High on the last byte of a picture. |

Every NAL unit begins with `00 00 00 01`. An IDR picture contains SPS (`67`), PPS (`68`) and slices (`65`).
A P picture contains slices (`41`). At a cycle start, SPS and PPS precede them, with a recovery point SEI (`06`)
for cycles of at most 16 pictures (section 5). Concatenate the pictures in order to make an Annex B file.

The picture size determines the SPS. The PPS has three to five payload bytes, excluding the start code and NAL
header. Its length depends on `qp` and the chroma QP offset.

A FIFO of 4096 bytes stands before this port. When less than half of it is free, the encoder pauses. No byte is lost,
however long `m_tready` stays low, but a long pause reaches the video input.

### Reference memory, burst port (`h264_enc_720p`)

| Port | Direction | Bits | Meaning |
|---|---|---:|---|
| `mem_cmd_valid` | out | 1 | Valid of a command. |
| `mem_cmd_ready` | in | 1 | Ready of a command. |
| `mem_cmd_we` | out | 1 | 1: write. 0: read. |
| `mem_cmd_addr` | out | 28 | Byte address of the first beat, a multiple of 16. |
| `mem_cmd_len` | out | 8 | Number of beats - 1: 0 for writes, 0 or 1 for reads. |
| `mem_wdata_valid` | out | 1 | Valid of a write beat. |
| `mem_wdata_ready` | in | 1 | Ready of a write beat. |
| `mem_wdata` | out | 128 | 16 bytes, the one with the lowest address in bits 7:0. |
| `mem_wstrb` | out | 16 | Bit i: write byte i. The other bytes in the memory keep their value. |
| `mem_wlast` | out | 1 | Last beat of the write. |
| `mem_wresp_valid` | in | 1 | One write is complete, for every clock in which it is high. There is no ready. |
| `mem_rdata_valid` | in | 1 | Valid of a read beat. |
| `mem_rdata_ready` | out | 1 | Ready of a read beat. |
| `mem_rdata` | in | 128 | 16 bytes in the same order. |
| `mem_rlast` | in | 1 | Last beat of the read. |

Section 7 has the rules for the memory.

### Reference memory, AXI4 (`h264_enc_720p_axi4`)

`m_axi_*` is an AXI4 master with 128 data bits, 28 address bits and 4 ID bits.

| Signals | Value |
|---|---|
| `awsize`, `arsize`, `awburst`, `arburst` | 16 bytes, INCR |
| `awlen` | 0: every write has one beat, with byte strobes |
| `arlen` | 0 or 1; no burst crosses a 4 KiB boundary |
| `awid`, `arid`, `awlock`, `arlock`, `awprot`, `arprot`, `awqos`, `arqos` | 0 |
| `awcache`, `arcache` | `4'b0011` |
| Outstanding | up to 16 writes and 8 reads |

In a Vivado block design set the parameters of this interface, for example with the attribute `X_INTERFACE_PARAMETER` in
your wrapper: `NUM_READ_OUTSTANDING` 8, `NUM_WRITE_OUTSTANDING` 16, `MAX_BURST_LENGTH` 2 and `SUPPORTS_NARROW_BURST` 0.
Vivado 2026.2 gave a module without them 2 reads and 2 writes at a time and built its SmartConnect for that. Section 7
shows how much slower this can make the encoder.

Write data can appear before their address has been accepted, as AXI allows. `axi_fault` (in `clk`) goes high when the
encoder uses a response other than OKAY, or one with an ID other than 0. Such a response can have waited in the clock
crossing before. `axi_fault` stays high until reset. The encoder goes on, but the stream is no longer reliable.

Constrain the clock crossing after the two clocks are defined: `read_xdc -ref h264_enc_720p_axi4
syn/h264_enc_720p_axi4.xdc`. The file names the crossings inside the encoder only; other paths between the two clocks
keep the analysis of your design. It uses the names that the pins have after synthesis in Vivado: look for warnings
about pins that are not found. In another tool set the same limits for the delay of a path without clock skew: into the
first register of each pointer synchroniser at most the shorter clock period, out of the FIFO memories at most one
period of the clock that reads, and no check into the reset synchronisers.

### Status

All in `clk`. The pulses last one clock and have no handshake.

| Port | Bits | Meaning |
|---|---:|---|
| `picture_done` | 1 | Pulse: the reconstruction of a picture is complete in the memory. |
| `commit_count` | 16 | Number of these pulses since reset, modulo 65536. |
| `picture_cycles` | 24 | Clocks from the first input beat of a picture to its `picture_done`, modulo 2^24. |
| `picture_cycles_valid` | 1 | Pulse one clock after `picture_done`: `picture_cycles` is new. |
| `boundary_cycles` | 24 | Clocks from a `picture_done` to the internal start of the next picture. A longer time than 2^24 - 1 is given as this number. From 2^32 clocks on (43 s at 100 MHz) the value can be too small. |
| `boundary_cycles_valid` | 1 | Pulse one clock after that start: `boundary_cycles` is new. |
| `max_mb_cycles` | 16 | Largest distance in clocks between two macroblocks of one picture since reset. Each distance counts modulo 65536: after a longer stall the value is too small. |
| `fault_vec` | 8 | Faults, section 11. 0 in normal operation. |
| `axi_fault` | 1 | AXI4 variant only, see above. |

`picture_done` tells about the memory, not about the stream. The stream of a picture ends with the transfer with `m_tlast`,
which can come later.

### Status of the rate control

All in `clk`, levels. Pictures with `set_cbr` = 0 do not change them.

| Port | Bits | Meaning |
|---|---:|---|
| `st_f` | 24 | Bytes in the virtual buffer. It changes at the end of a picture. At the start of one it falls if pictures were left out, and becomes 0 if the rate control starts anew. |
| `st_f_hwm` | 24 | Highest value of `st_f` after a picture since reset or `st_clear`. |
| `st_pic_bytes` | 24 | Last picture: bytes, including the start codes of four bytes each, which the level limits of section 1 leave out. |
| `st_target` | 24 | Last picture: bytes the controller planned. |
| `st_start_qp` | 6 | Last picture: QP of the first macroblock row. |
| `st_qp_lo`, `st_qp_hi` | 6 | Last picture: lowest and highest QP of a row. |
| `st_rows_at_max` | 16 | Counter of macroblock rows with the highest QP allowed, `set_qp_max`. |
| `st_guard` | 16 | Counter of rows at which the buffer was nearly full. The QP is then raised by 4, but not above `set_qp_max`. |
| `st_overflow` | 16 | Counter of pictures that went over the size of the virtual buffer. |

A reset does not change the five values of the last picture: they are valid after the first picture with rate control.
At the end of a picture they change in several steps, the last one at most 120 clocks after the first, and no port
tells when they are complete. Read these five twice, 1000 to 3000 clocks apart; two pictures never end so close to each
other. Equal readings then belong to one picture: the last one, or the one before it if the values had not changed yet.
The counters stop at 65535.

## 5. Coding a sequence

For every picture do two things, in any order: request it, and send its samples. The encoder matches requests and
pictures by their order.

- Do not hold back the request until the whole picture has been sent. The input buffer holds 40 luma lines. Without
  a request it fills up and `s_tready` stays low. Only a picture of up to 40 lines fits into it as a whole.
- The samples of the next picture can follow at once. After the last beat of a picture `s_tready` is low until the encoder
  has taken the last macroblock row from the buffer.
- One picture can be requested while another one is coded. It starts by itself.
- The first picture after a reset is an IDR picture. A P picture without a picture before it waits for ever, and no fault
  is reported.
- After buffering 16 luma lines the encoder can prepare the picture. In a P picture each search waits for its part of
  the reference. Coding waits for preparation, completion of the preceding coding pass and the starting QP.

With a positive `PERIOD`, this module requests one IDR followed by `PERIOD` - 1 P pictures and repeats.
With `PERIOD` = 0 it requests one initial IDR and then only P pictures. For refresh use 0 or a period longer than
a cycle. For example, at 1280x720 with three rows per refresh, use 0 or at least 16. Only accepted requests advance
`frame_num`. It wraps from 15 to 0 even on a P picture. A cycle start leaves the count running. Keep `enable` low
when you have no new picture to request.

```systemverilog
module picture_requests #(
    parameter int PERIOD = 10                   // 0 for one IDR, otherwise 1 to 65536
) (
    input  wire        clk,
    input  wire        rst,
    input  wire        enable,                  // request pictures
    output logic       frame_start,
    input  wire        frame_ready,
    output logic       frame_is_p,
    output wire  [3:0] frame_num,
    output logic [3:0] idr_pic_id
);
    logic [15:0] position;                      // coded pictures since the last IDR, modulo 65536
    assign frame_num  = position[3:0];
    always_ff @(posedge clk) begin
        if (rst) begin
            frame_start <= 1'b0;
            frame_is_p  <= 1'b0;
            position    <= 16'd0;
            idr_pic_id  <= 4'd0;
        end else if (!frame_start) begin
            frame_start <= enable;
        end else if (frame_ready) begin         // the request has been taken
            frame_start <= 1'b0;
            if (PERIOD != 0 && int'(position) == PERIOD - 1) begin
                frame_is_p <= 1'b0;
                position   <= 16'd0;
                idr_pic_id <= idr_pic_id + 4'd1;
            end else begin
                frame_is_p <= 1'b1;
                position   <= position + 16'd1;
            end
        end
    end
endmodule
```

The first clocks of a sequence, with this module and a source that never pauses. The columns show the values at the rising
edge that ends each clock, `s_tdata` in hexadecimal:

```
clock             1      2      3      4      5      6
frame_start       1      0      1      0      1      1
frame_ready       1      0      1      0      0      0
frame_is_p        0      1      1      1      1      1
frame_num         0      1      1      2      2      2
s_tvalid          1      1      1      1      1      1
s_tready          1      1      1      1      1      1
s_tdata        1F1E   2321   2725   2A28   2E2C   3130
s_tuser           1      0      0      0      0      0
s_tlast           0      0      0      0      0      0
```

- Clock 1: the request for the IDR picture is taken, and so is the first beat of line Y0 with the samples 1E and 1F.
- Clock 2: the waiting request becomes the current one. Preparation can begin once the buffer holds 16 luma lines.
- Clock 3: the request for the first P picture is taken. It waits.
- From clock 5 on: the request for the second P picture is held until the IDR picture is complete.
- A line of 128 samples ends in clock 64 with `s_tlast` = 1. Clock 65 has the first beat of line C0.

At the end of a picture the last byte with `m_tlast` and the pulse on `picture_done` come in either order, and a receiver
that pauses delays the byte. Wait for both before you change `qp`.

To leave out a source picture, do not request it and do not send its samples. With rate control, count it in `frame_gap`
of the next request.

### Slices

If a slice goes missing, the decoder can resume at the next slice. Expect errors in the missing rows and, through
deblocking, in a few lines on either side. Later pictures can copy those errors until refresh or an IDR renews the area.

For positive `frame_slice_rows` = n, every row whose number is a multiple of n begins a slice. Zero leaves only the
picture start and any break that refresh needs. You can change n on each picture. Each slice adds a start code and
a header. Its first row loses prediction from above. The filter works across ordinary slice edges, so exact samples
there need both slices.

For evenly spaced pictures after the first, the slice limit is MaxMBPS / SliceRate / picture rate where Table A-4
specifies SliceRate. At Level 3.1 and 30 pictures/s this gives 108,000 / 60 / 30 = 60 (Tables A-1 and A-4).
At 1280x720 the encoder makes at most 45 slices. At Level 4.0 the limit is 245,760 / 60 / 30, rounded down 136.
At 1920x1080 the encoder makes at most 68. Check other levels yourself. Some have no such limit.

### Intra refresh

An IDR picture can take several times as many bytes as a P picture. To spread the cost over time, start with an
IDR and use P pictures that each code a band of rows without a reference. After a full cycle the picture no longer
depends on pictures before the cycle.

Set R = `frame_refresh_rows`. Zero turns refresh off. For positive R the encoder starts the first band at row 0.
Each P picture refreshes R rows from the first unrefreshed row, or all remaining rows if fewer than R remain.
Reaching the bottom ends the cycle. The next cycle starts at row 0. A cycle takes n = `H_MBS` / R
pictures, rounded up. At 1280x720 with R = 3 that is 15 pictures, half a second at 30 pictures/s.

- Keep R constant until the cycle ends or an IDR arrives. The recovery message, when present, fixes the recovery time
  at the start. Reducing R or turning refresh off early can make the message wrong. A decoder may then display
  incorrect rows.
- Every cycle starts with SPS and PPS. For n up to 16, a recovery point SEI message lets a decoder join here and
  display exact pictures after n - 1 more coded pictures. This requires R at least `H_MBS` / 16 rounded up (3 at
  1280x720, 5 at 1920x1080). Longer cycles still refresh every row, but the count cannot fit the range of
  `frame_num` (0 to 15). The encoder omits the message. A decoder may wait for an IDR.
- FFmpeg (version 9.1) cannot join at a cycle whose first picture has `frame_num` 0. It has no reference picture then,
  drops that picture and can show wrong rows until the next cycle ends. Join at another cycle, or give the
  decoder any IDR picture from this core with the same picture size first.
- The row below the band starts a slice even with `frame_slice_rows` = 0. The filter skips the edge above this row.
  Motion vectors in the row above the band cannot reach below it. These rules keep old errors out of refreshed rows.
- An IDR, a P picture with R = 0 or a reset ends the cycle. The next cycle starts at row 0.
- For rate control with one initial IDR use the case with no planned end in section 6.

The model coded four 352x288 clips (18 rows) at 30 pictures/s with targets of 1200, 1500, 600 and 250 kbit/s,
respectively, and QP limits of 20 and 44. Each run coded 50 pictures. We compared periodic IDR pictures with one
initial IDR and refresh at the same target. The runs with refresh kept `set_p_target` at `set_mean`, without the
payback of section 6. The ranges below use pictures 10 to 49, excluding the initial IDR.
The size ratio divides the largest picture by the mean bytes per picture allowed by the target rate.

| Schedule | Largest picture / target mean | Mean luma PSNR difference from IDR every 10 pictures |
|---|---:|---:|
| IDR picture every 10 pictures | 2.62 to 3.77 | 0 dB |
| R = 2, cycle of 9 pictures | 1.26 to 2.06 | -0.40 to +1.50 dB |
| R = 3, cycle of 6 pictures | 1.25 to 1.85 | -0.67 to -0.47 dB |

### Dropping small coefficients

With `frame_drop` = 1 the encoder clears quantised luma levels in inter macroblocks before reconstruction and coding.

1. Clear each 8x8 block whose only nonzero level is 1 or -1.
2. If at most three nonzero levels remain across the four blocks and each is 1 or -1, clear the whole luma macroblock.

With no luma levels left, the encoder skips only if all chroma levels are zero and the vector matches the skip
vector that the decoder infers. Dropping does not directly affect chroma levels or intra macroblocks. Filtering can
change reconstructed samples, including chroma. Later predictions can carry those changes forward. In still areas an
error can persist until the encoder codes more coefficients or uses intra prediction. At fixed QP, dropping usually
saves bits and loses some detail. Try a lower QP. Rate control usually lowers it if the pictures shrink.

The model coded five 1280x720 clips at constant QP, each with one IDR and 11 P pictures. Each entry averages the
five differences from coding the same clip at the same QP without dropping.

| QP | Byte change vs. no dropping | Luma PSNR change vs. no dropping |
|---:|---:|---:|
| 22 | -4.8 % | -0.11 dB |
| 26 | -7.9 % | -0.20 dB |
| 30 | -14.4 % | -0.37 dB |
| 34 | -15.5 % | -0.43 dB |
| 38 | -11.9 % | -0.37 dB |

At equal luma PSNR these clips used 4.1 % fewer bits on average (Bjontegaard rate), from 6.6 % fewer to 0.2 % more.

### Chroma QP offset

Use a negative `frame_chroma_qp_offset` for finer colour detail, for example on red lettering or edges for chroma
keying. Use a positive offset to save bits when colour detail matters less. Tie the input to 0 for no adjustment.

The encoder samples the signed input when `frame_start` and `frame_ready` are both high. Only a picture with a PPS
sets the offset. This means an IDR picture or a P picture that starts a refresh cycle. The encoder applies the
offset to that picture and keeps it until the next PPS. It ignores the input on every other request.

- With an IDR every 10 pictures and refresh off, set -6 on picture 0 and +3 on picture 10. Pictures 0 through 9
  use -6 and pictures 10 through 19 use +3.
- With one IDR at picture 0 and three rows of refresh per P picture at 1280x720, each cycle takes 15 pictures.
  A value of -3 on picture 1 applies through picture 15. Set 0 on picture 16 to remove the offset.

The encoder first limits `qp` to 10 through 51. At each PPS it limits the offset to the range from
`max(-12, 4 - qp)` to +12. At `qp` = 10 a request for -12 gives -6. From `qp` = 16 the full range applies.
This uses the input `qp` with rate control too, not the QP of a row.
The PPS field `chroma_qp_index_offset` carries this limited value for both Cb and Cr.

For each macroblock the encoder adds the offset to the luma QP, clips the sum to 0 through 51 and maps it
through H.264 Table 8-15. For example, luma QP 30 with offset 0 gives chroma QP 29. The encoder uses the result
for chroma AC and DC quantisation and inverse quantisation. For deblocking it maps each side of an edge before
averaging the two chroma QPs.

At constant QP, changing only the offset leaves every reconstructed luma sample identical. With rate control,
the extra bits for finer chroma can raise the luma QP and cost luma detail.

We measured changes in size and PSNR from offset 0 at offsets -12, -6, -3, +3, +6 and +12 over 12 pictures
of each of five 1280x720 clips at constant QPs 22, 26, 30, 34 and 38. Each entry averages the 25 differences.
The ranges are those of the five clip means.

| Offset | Bytes, mean (range over the clips) | PSNR Cb | PSNR Cr |
|---:|---:|---:|---:|
| -12 | +86.3 % (+53.2 to +139.7) | +5.39 dB | +4.80 dB |
| -6 | +18.7 % (+13.2 to +26.6) | +2.31 dB | +2.09 dB |
| -3 | +6.3 % (+4.2 to +8.4) | +1.08 dB | +1.01 dB |
| +3 | -3.2 % (-4.4 to -2.1) | -0.97 dB | -0.90 dB |
| +6 | -4.7 % (-6.5 to -3.1) | -1.74 dB | -1.66 dB |
| +12 | -6.0 % (-8.8 to -4.0) | -2.95 dB | -2.89 dB |

We measured the effect of the offset over 60 pictures of each clip with rate control set to that clip's
bit rate at constant QP 30.

| Offset | Bytes, mean (range over the clips) | Mean luma QP | PSNR Y | PSNR Cb | PSNR Cr |
|---:|---:|---:|---:|---:|---:|
| -12 | +0.5 % (-0.7 to +1.8) | +3.8 | -2.06 dB | +3.41 dB | +3.16 dB |
| -6 | -0.2 % (-0.5 to +0.0) | +1.2 | -0.60 dB | +1.93 dB | +1.83 dB |
| -3 | +0.3 % (+0.0 to +0.9) | +0.4 | -0.20 dB | +0.97 dB | +0.93 dB |
| +3 | +0.2 % (-0.7 to +1.2) | -0.2 | +0.12 dB | -0.84 dB | -0.77 dB |
| +6 | -0.3 % (-1.4 to +0.4) | -0.2 | +0.16 dB | -1.68 dB | -1.58 dB |
| +12 | -0.1 % (-1.0 to +0.5) | -0.3 | +0.23 dB | -2.82 dB | -2.79 dB |

At the same target rate, offset -3 gave about 0.95 dB more in both chroma planes for 0.2 dB less in luma. A positive
offset gave at most 0.23 dB more in luma on average.

## 6. Rate control

With `set_cbr` = 1 the encoder aims at a mean bit rate. The controller plans the size of every picture and corrects the QP
from one macroblock row to the next. It works with a virtual buffer: every coded picture adds its bytes, every source
picture, coded or left out, takes `set_mean` bytes away. The plan for a picture is `set_p_target` or
`set_idr_target`. It is smaller when pictures before it were too large or the buffer is nearly full, and larger when they
were too small.

The controller counts both luma and chroma bits. It adjusts the luma QP and keeps the offset from the PPS.
The limits `set_qp_min` and `set_qp_max` apply to luma. Each row uses the chroma mapping in section 5.

The QP of a row is chosen when all macroblocks before the row but the last four have been counted. With `W_MBS` = 4
none has been counted for the second row, which therefore has the QP of the first. Inside a picture the stream can
change the QP only with a macroblock that has coefficients or is Intra 16x16. Until the first such macroblock of a row,
a decoder keeps the last QP that the stream has given.

Use integer arithmetic and round down except for `T`, which rounds to the nearest integer and from a half to the even
one. For periodic IDR pictures, `N` is the positive interval between them. The IDR target is `W` = 4 times the P target.
`T` measures a source picture in clocks of `clk`. Computed with it, the inputs are those of the reference model: 12,499
for `set_mean` at 3 Mbit/s, 30 pictures/s and 100 MHz, where the direct division gives 12,500. The products need
64-bit integers. The picture size plays no part.

```
T              = clock frequency / pictures per second
set_mean       = bit rate x T / (8 x clock frequency)
set_p_target   = set_mean x N / (N - 1 + W)
set_idr_target = W x set_p_target
set_buf        = 5 x set_mean
set_qp_min     = 20
set_qp_max     = 44
```

Example: 4 Mbit/s at 30 pictures/s and 100 MHz, one IDR picture every 10 pictures.

| Input | Calculation | Value |
|---|---|---:|
| `set_mean` | 4,000,000 x 3,333,333 / 800,000,000 | 16,666 |
| `set_p_target` | 16,666 x 10 / 13 | 12,820 |
| `set_idr_target` | 4 x 12,820 | 51,280 |
| `set_buf` | 5 x 16,666 | 83,330 |

The function `rate_settings` of the reference model computes them, section 9:
`rate_settings(4_000_000, fps=30, idr_period=10, clock_hz=100_000_000)`.

For one IDR picture with no planned end, start with `set_p_target = set_mean` and `set_idr_target = 4 x set_mean`.
The model gives these values for `idr_period=0` in `rate_settings`. Its default buffer of 5 x `set_mean`
limits the first IDR budget to 3 x `set_mean`. Use `set_buf = 6 x set_mean` to allow the full first IDR target.

With these targets nothing makes up for the larger target of the IDR picture, and the virtual buffer can stay about
half full. Lower the P target for 96 P pictures to pay the difference back. Use signed integers and round the division
down. Here `P` is the usual P target.

```
cut          = max(0, set_idr_target - set_mean) / 96
set_p_target = max(0, P - cut)
```

At 4 Mbit/s, 30 pictures/s and 100 MHz, `T` is 3,333,333 clocks. The mean is 16,666 bytes and the IDR target
is 66,664. The difference of 49,998 bytes gives a cut of 520 bytes, with 78 left over. Use 16,146 bytes for pictures
1 to 96 and 16,666 from picture 97 on.

- Every IDR picture adds 96 cuts of the size calculated for it, also one that a receiver has requested. Use the cuts up
  in this order, one for each accepted P picture. Then go back to `P`. If the rate has stayed the same, this means: add
  96 to the count still left.
- If the rate changes, take the cuts still left from the `P` of the present rate. They keep their size.
- A picture that is left out uses no cut.
- When the controller starts anew, its buffer is empty. Drop the cuts still left. An IDR picture that starts it adds its
  96 as usual.
- Change only the P target, not the IDR target. This needs neither `rc_reset` nor an IDR picture.
- With periodic IDR pictures the formula with `N` already contains the difference. Leave the P target alone.

Apart from rounding and the limit at 0, the cuts pay back the planned difference. The real size of the pictures, and
with it the level of the buffer, depends on the scene.

We measured the effect in the model on seven clips of 1280x720, 300 pictures each: five natural scenes and two clips
joined from them. The runs used three rows of refresh, `set_buf = 6 x set_mean` and the bit rates of constant QP 30 and
36. Of the 20 runs 14 had one IDR picture and a constant rate, three had a second IDR picture at picture 150, and three
had half the rate for 100 pictures from picture 100 on.

| Measure | Without payback | With payback |
|---|---:|---:|
| Rows at which the buffer was nearly full (`st_guard`), from picture 30 on | 9,204 | 858 |
| Rows with `set_qp_max`, from picture 30 on | 19,602 | 16,143 |
| Time to drain the virtual buffer at the target rate, median | 82 ms | 30 ms |
| Largest difference from the target rate over a whole run | 1.5 % | 0.6 % |

The gain is room in the buffer and, on a channel with the target rate, less delay. It is not a better picture in
general. In the 14 runs with one IDR picture and a constant rate, luma PSNR corrected to equal rate changed by -0.07 to
+0.08 dB, in the mean by 0.00 dB. From picture 30 on, slightly more of their rows had `set_qp_max`, 12,993 instead of
12,430. In the three runs with a second IDR picture PSNR rose by 0.20 dB in the mean.

On our camera board we made two recordings of 60 seconds at 4 Mbit/s with a buffer of 6 x `set_mean`, one with payback
and one without. The encoder was that of version 1.2.0. The recordings did not start alike. The one with payback
followed another IDR picture by about a second, and we estimate that its buffer already held 1.8 x `set_mean`. Its host
planned 192 cuts of the P target, 96 for each of the two IDR pictures, and asked for the usual P target again after 197
coded pictures. The other recording began with an empty buffer.

| Measure | Without payback | With payback |
|---|---:|---:|
| Level of the buffer after three seconds, median of one sample a second | 3.2 x `set_mean` | 1.6 x `set_mean` |
| `st_guard` and `st_rows_at_max`, first three seconds | 0 and 0 | 124 and 52 |
| `st_guard` and `st_rows_at_max`, after that | 60 and 20 | 0 and 0 |

The scene was the same, but its motion was not. Two recordings cannot show how much of the difference is due to payback.

Rules and limits:

- The controller has been tuned and tested with `W` = 4 and a buffer of 5 pictures.
- To allow the full IDR target in an empty buffer, reserve at least 1.5 times `set_idr_target` in `set_buf`.
  With `W` = 4 the five-picture buffer falls short for `N` above 15, apart from rounding. Six pictures suffice for
  every interval. Bytes already in the buffer reduce the room further.
- When less than a quarter of the virtual buffer remains during a picture, the controller raises the QP by 4 from row
  to row, at most to `set_qp_max`. The lowest rows of a large picture then become coarser. If the host keeps
  `set_p_target` at `set_mean` without payback, an excess can stay in the buffer. An earlier camera recording shows how
  far this can go: 60 seconds at 4 Mbit/s with version 1.2.0, refresh and an offset of -3. The buffer of 6 x `set_mean`
  was 59 % full in the median of one sample a second, and 1.3 % of the rows had `set_qp_max`. In 600 seconds with
  version 1.1.0, 0.3 % had it.
- A change of the rate needs neither `rc_reset` nor an IDR picture.
- The controller starts anew by itself after a reset and after a picture with constant QP. The next picture then starts with
  the QP `qp`, limited to `set_qp_min` and `set_qp_max`, and the controller corrects it from row to row.
- The rate can stay below the target. When a scene is simple, the QP reaches `set_qp_min` and the pictures need fewer bytes
  than planned. No filler data are written.
- The rate can exceed the target. When the QP is at `set_qp_max`, the encoder cannot save more. `st_rows_at_max` counts
  the rows at this limit, `st_overflow` the pictures that went over the virtual buffer. The encoder never leaves out a
  picture by itself: leave out source pictures when the channel cannot take them.
- `set_buf` controls the encoder's virtual buffer. The decoder has its own buffer. The stream carries no buffer model.
  Check the limits for VCL data and total picture size at the signalled level separately (section 1).

## 7. Reference memory

### Layout

The memory holds two pictures. The encoder writes them in turn, `PIC0_BASE` first after a reset, and reads the one it
wrote before. In the table W = 16 x `W_MBS` and H = 16 x `H_MBS`. H is the coded height. Each bank holds
the full reconstruction, including the lines a decoder cuts off before display.

| Plane | Offset in the bank | Bytes per line | Offset at 1280x720 | Bytes per line at 1280x720 |
|---|---|---:|---:|---:|
| Y | 0 | W | 0 | 1280 |
| Cb | W x H | W / 2 | 921,600 | 640 |
| Cr | W x H x 5 / 4 | W / 2 | 1,152,000 | 640 |

A bank has W x H x 3 / 2 bytes, 1,382,400 at 1280x720. The first sample of a line has the lowest address, and the lines
follow each other without a gap. Others can read a picture from its own `picture_done` to that of the following
picture. After that the encoder may write to the bank again.

At 1920x1080 each bank holds 1088 luma lines and 544 lines of each chroma plane, 3,133,440 bytes in all.
The default `PIC1_BASE` would put the second bank inside the first and stop elaboration. With `PIC0_BASE` = 0
and `PIC1_BASE` = `28'h030_0000` the memory needs 6,279,168 bytes.

### Rules for the memory

1. Reads return in the order of their commands. Writes complete in the order of theirs. Reads and writes are independent
   of each other.
2. A write is complete when every read accepted later returns the new bytes. Give `mem_wresp_valid`, or the AXI
   response, only then and exactly once per write. `mem_wresp_valid` can come in the clock that takes the last beat of the
   data, but not before. For the AXI response the rules of AXI4 apply.
3. A byte whose strobe is 0 must not change. Many writes are partial, and an address can be written again with
   other strobes.
4. Any latency and any pause are allowed. They cost time, not correctness. A memory that cannot take another read or
   write holds the command back with its ready. On the burst port `mem_cmd_we` tells which of the two it is.
5. Burst port only: write data come after their command has been accepted, and the next command comes after the last write
   beat has been taken. The first beat of a read must not come in the same clock in which its command is accepted.
6. Keep the memory running after `picture_done`. The encoder then begins to read the new reference, also when the next
   picture has not been requested yet.
7. `picture_done` cancels nothing. A read command that waits stays until it is taken. Return every beat of all reads in
   order, also of reads that began before `picture_done`. The encoder drops the data that it no longer needs.
8. Finish every command that has been taken, also when no other follows. The encoder can wait for a response before it
   sends the next command, for example at the end of a picture.

### Traffic

| For one picture | In general | 1280x720 | 1920x1080 |
|---|---|---:|---:|
| Writes, each of one beat | `W_MBS` x (72 x `H_MBS` - 18) | 257,760 | 585,360 |
| Read beats, P picture | `W_MBS` x (44 x `H_MBS` - 20) | 156,800 | 356,640 |
| Read bursts of one or two beats, P picture, bank at a multiple of 32 | `W_MBS` x (29 x `H_MBS` - 13) | 103,360 | 235,080 |

The encoder reads the reference in pairs of macroblock columns, a little ahead of the search. A pair has the lines of
one macroblock row and a margin above and below it, 7 lines of luma and 3 of each chroma plane. The next row reads the
lines in its margin again. A luma line of a pair is one burst of two beats, a chroma line one beat. A burst that would
cross a 4 KiB boundary becomes two. That happens only if a bank does not begin at a multiple of 32. At 1280x720 it adds
401 to 445 bursts. Lines outside the coded picture are not read.

The numbers do not depend on the content. The counts in simulation at 1280x720 and 1920x1080 agree with the formulas.
The first IDR picture after a reset reads nothing. During a later IDR picture the encoder reads at most the first five
pairs and does not use them. All five are 340 beats at 1280x720, in 225 bursts if the bank begins at a multiple of 32.

At 1280x720 and 30 P pictures/s this makes 7.7 million writes and 3.1 million read bursts per second. The encoder writes
41.5 MB/s and reads 75.3 MB/s. The writes need about three times as many beats as full beats would, because most of them
are partial. So count beats, not bytes: 12.4 million beats of 16 bytes per second in both directions together. Count the
commands, too: 361,120 for a P picture without split bursts, about 100 for a macroblock. A memory that often does not
take them slows the encoder down.

At 1920x1080 and 30 P pictures/s the encoder makes 17,560,800 writes and reads 10,699,200 beats per second.
With both banks at multiples of 32 the reads take 7,052,400 bursts per second. The encoder writes 94.0 MB/s
and reads 171.2 MB/s. Including the unused bytes of partial writes, the bus carries 28,260,000 beats per second.

### Latency

Up to 16 writes wait for their responses and up to 8 reads for their data at a time. 16 more writes can queue in the
encoder before it pauses. If the memory takes 16 writes and 8 reads at a time, the latency hardly matters up to 100
clocks: in our simulation the slowest picture was then less than 0.1 % longer than with 30 clocks.

The tables show the slowest of the first three pictures of the 1280x720 sequence in section 8, in clocks. Section 8 has
a table for 1920x1080. The package bench ran
without pauses (`+stall=0`) and with the same latency for every read and write. The latency is its option `+lat`, in
clocks of the memory: the first beat of a read arrives `lat` + 1 clocks after its command at the earliest, and the
response of a write `lat` + 1 clocks after its command and data. `h264_enc_720p` with a memory that takes 16 writes and
8 reads at a time:

| `+lat` | 30 | 60 | 100 | 150 | 180 |
|---|---:|---:|---:|---:|---:|
| Slowest picture | 2,417,476 | 2,417,900 | 2,418,540 | 2,513,978 | 2,990,421 |

A memory that takes fewer reads at a time needs a shorter latency. When all its places are taken, the bench accepts the
next read one clock after the last beat of an earlier one at the earliest. For each number of reads we tried several
latencies. The table has the longest one that made the slowest picture less than 1 % longer than 2,417,476 clocks, and
the next one:

| Reads that the memory takes at a time (`+reads`) | 1 | 2 | 4 |
|---|---:|---:|---:|
| `h264_enc_720p`: longest `+lat` within 1 % | 15 | 30 | 60 |
| Slowest picture | 2,436,613 | 2,427,013 | 2,424,473 |
| Slowest picture with `+lat` 20, 35 and 70 | 2,972,143 | 2,567,322 | 2,620,082 |
| `h264_enc_720p_axi4`, both clocks 100 MHz: longest `+lat` within 1 % | 20 | 40 | 80 |
| Slowest picture | 2,419,097 | 2,419,026 | 2,419,147 |
| Slowest picture with `+lat` 25, 45 and 90 | 2,885,659 | 2,510,406 | 2,447,813 |

With a longer latency the encoder slows down, and the stream stays the same. The burst port of `h264_enc_720p` sends all
commands one after the other, so a read that waits holds up the writes behind it. With one read at a time and `+lat=30`
the slowest picture took 4,012,098 clocks, with the AXI4 port 3,397,392. At 100 MHz the budget is 3,333,333 clocks per
picture at 30 pictures/s.

The writes count, too. When the memory took only 2 reads and 2 write addresses at a time (`+reads=2 +writes=2`), the
slowest picture with the AXI4 port took 2,418,760 clocks at `+lat=16`, 2,877,351 at 20 and 4,154,794 at 30. The memory
of the bench takes the data of further writes before their addresses, so a memory that does not may be slower.

The encoder writes one picture while it reads the other. If both lie in one bank of a DRAM, the memory must change the
open row again and again. So put them into different banks if you can. With the DDR3 controller of the Arty board this is
`PIC1_BASE` = `28'h200_0000`. In the simulation of section 8, note 3, the slowest 1280x720 picture then took 2,417,616
clocks, 5,276 fewer than with both pictures in one bank. On the Genesys 2 we used `28'h800_0000`.

## 8. Speed and resources

### 1280x720 on Artix-7

| Quantity | Value | Condition |
|---|---:|---|
| LUTs | 18,565 | 1 |
| of these used as memory, 90 of them as shift registers | 1,849 | 1 |
| Flip-flops | 18,204 | 1 |
| Block RAM tiles of 36 Kbit | 34.0 | 1 |
| DSP blocks | 4 | 1 |
| Setup and hold slack at 100 MHz | +0.378 ns, +0.015 ns | 1 |
| With the AXI4 port, in addition | 351 LUTs, 275 flip-flops | 2 |
| Setup and hold slack with the AXI4 port | +0.301 ns, +0.014 ns | 2 |
| Slowest picture | 2,422,892 clocks | 3 |
| Mean of the pictures | 2,395,113 clocks | 3 |
| First IDR picture | 2,055,207 clocks | 3 |
| Slowest picture as a share of 1/30 s at 100 MHz | 72.7 % | 3 |

1. `h264_enc_720p` for 1280x720, alone in an Artix-7 `xc7a100tcsg324-1` (speed grade -1), placed and routed out of context
   by `syn/build.tcl` with `route=1` in Vivado 2025.2.1.
2. The difference between `h264_enc_720p_axi4`, built by the same script with `axi_clk` at 142.9 MHz (`axi_period=7.0`),
   and note 1. It needs no additional block RAM and no additional DSP block.
3. We simulated 20 pictures of a natural 1280x720 sequence at QP 30 with offset 0, including two IDR pictures, with
   `h264_enc_720p_axi4` and the DDR3 controller of an Arty A7-100T (AMD MIG 7 series, `axi_clk` at 81.25 MHz). Both
   pictures were in one bank of the DRAM. The PHY and the DRAM were a model, set up with latencies measured on the
   board. The source and sink never paused. A picture counts from its first input beat to `picture_done`. 1/30 s has
   3,333,333 clocks.

The number of clocks depends on the content, on the memory and on the pauses of source and sink. More detail in the
picture, a lower QP and a slower memory raise it. There is no proven upper limit. Measure your own material with
`picture_cycles`.

With the package bench (`lat` = 20, `stall` = 0), the slowest picture of the sequence in note 3 took 2,417,336
clocks in both runs. One used slices of 5 rows, refresh of 3 rows, dropping and offset -6. The other used none of them.

With chroma QP offset -12 the slowest picture of this sequence also took 2,417,336 clocks, although the stream grew from
565,849 to 1,226,484 bytes. The largest number in ten settings of two natural sequences was 2,417,678 clocks, at QP 10,
with offset 0 and with offset -6.

The slack is that of one build. Many paths of the encoder end close to 10 ns on this speed grade, and builds of the same
function have differed by some tenths of a nanosecond. The tools stop improving when the slack is zero, so ask for a little
more than you need while they place and route, as `syn/build.tcl` does with `margin`. If your design does not reach 100 MHz,
a slower `clk` is possible as long as your slowest picture still fits into the time of one picture.

A live source also needs its lines taken in time. For 1280x720 at 30 pictures/s with 750 lines per picture including
blanking (CTA-861), we ran 20 pictures at QP 30 and 6 at QP 10 in the bench with `+lat=30` and no pauses. At
74.25 MHz (`+line=3300 +lines=750`) no line waited. At 72 MHz (`+line=3200`) one line waited more than 50,000 clocks.

### 1920x1080 on Kintex-7

Both modules met timing at 175 MHz on a Kintex-7 `xc7k325tffg900-2`. We placed and routed each alone, out of
context, with `syn/build.tcl` and `route=1` in Vivado 2026.2. We used the parameters for 1920x1080 in section 3,
`period=5.714` and, for the AXI4 module, `axi_period=6.667` (`axi_clk` at 150 MHz).

| Quantity | `h264_enc_720p` | `h264_enc_720p_axi4` |
|---|---:|---:|
| LUTs | 18,792 | 19,125 |
| Flip-flops | 18,291 | 18,528 |
| Block RAM tiles of 36 Kbit | 43.5 | 43.5 |
| DSP blocks | 4 | 4 |
| Setup slack | 0.395 ns | 0.193 ns |
| Hold slack | 0.053 ns | 0.051 ns |

The longer lines account for the extra block RAM compared with 1280x720.

With the same parameters `h264_enc_720p` also met timing at 100 MHz on the Artix-7 `xc7a100tcsg324-1` in Vivado
2025.2.1. It took 18,547 LUTs, 18,291 flip-flops, 4 DSP blocks and 43.5 block RAM tiles, with 0.150 ns of setup slack
and 0.018 ns of hold slack. That clock is too slow for 30 pictures/s, see below.

**Simulation**

We ran the six sequences of section 3 with `+lat=30` and no pauses. Three of them are a natural 1280x720 clip,
mirrored to fill 1920x1080, one is grey and two are random samples. The slowest picture took 5,452,032 clocks on
`h264_enc_720p`, 668.1 per macroblock. On `h264_enc_720p_axi4` with `clk` at 175 MHz and `axi_clk` at 150 MHz
it took 5,452,180 clocks. The first IDR picture took 4.63 to 5.07 million clocks.

At 175 MHz the slowest picture took 93.5 % of the 5,833,333 clocks in 1/30 s. By this measure 30 pictures/s
from a memory need at least 163.6 MHz. A live source needs more, see below. At 100 MHz on an Artix-7 the
measure gives 18.3 pictures/s at 1920x1080, short of 30.

We also varied the memory latency for one IDR and one P picture. The tables give the slower picture in clocks
of `clk`. For `h264_enc_720p` the latency counts clocks of `clk`.

| `+lat` | 10 | 30 | 60 | 100 | 120 | 150 |
|---|---:|---:|---:|---:|---:|---:|
| Slowest picture | 5,451,637 | 5,451,884 | 5,452,308 | 5,452,948 | 5,453,419 | 5,667,820 |

For `h264_enc_720p_axi4` the latency counts clocks of `axi_clk` at 150 MHz, with `clk` at 175 MHz.

| `+lat` | 15 | 30 | 60 | 90 | 120 |
|---|---:|---:|---:|---:|---:|
| Slowest picture | 5,451,792 | 5,452,032 | 5,452,558 | 5,453,158 | 5,504,963 |

Latency made little difference up to 120 clocks on the burst port and 90 on AXI4. At 150 clocks on the burst
port the slower picture took 97.2 % of 1/30 s at 175 MHz.

**Live video**

A live 1080p30 source sends 2200 x 1125 samples per picture at 74.25 MHz including blanking (CTA-861).
Sixteen lines arrive in 474.1 us. In the slowest picture of the six sequences a macroblock row took 80,179 clocks
on average, and that fits into this time from 169.2 MHz on. A single row can take longer than the average. The
buffer of 40 lines has to make up for that. When it is full, `s_tready` stays low and a source that cannot wait
loses samples.

We sent the six sequences to `h264_enc_720p` in the bench at the pace of this source, with 1125 lines per
picture, `+lat=30` and no pauses:

| `clk` in MHz | 163.6 | 165 | 166 | 166.7 | 175 |
|---|---:|---:|---:|---:|---:|
| Clocks per luma line (`+line`) | 4,847 | 4,888 | 4,918 | 4,939 | 5,185 |
| Longest wait of a line in clocks | 80,355 | 37,346 | 5,876 | 0 | 0 |

In these runs no line waited from 166.7 MHz on. For a live source we recommend at least 169.2 MHz, or a buffer of
your own in front of the encoder. A slower memory or a stream sink that pauses for long needs more. Section 10 gives
the bench options to try it with the latency of your memory.

**On a Genesys 2 board**

We ran `h264_enc_720p_axi4` on the same Kintex-7 part with `axi_clk` at 150 MHz. The AMD MIG 7 series
controller drove DDR3 at 1800 MT/s. We read the source pictures from DDR3 and wrote the stream,
reconstruction and clock counts back to it. We used no camera. Long runs repeat a clip of 20 pictures forwards and
backwards. In every run each byte of the stream and of the last two reconstructed pictures matched the model. Earlier
reconstructions are overwritten during a run. A line waits when its first beat is taken later than the pace asks for.

- At 1920x1080 with `clk` at 175 MHz we ran 5,358 pictures at 30 pictures/s with 5,185 clocks per luma
  line, the pace of a live source. No picture was late and no line waited. At this pace a picture takes longer,
  as its lines come one by one: up to 5,738,463 clocks (32.8 ms) from the first input to the end.
- At the same size and clock without a pace, the slowest of 40 pictures at 8 Mbit/s with all options took
  5,458,108 clocks, 93.6 % of the 5,833,333 clocks in 1/30 s. For this run we set `set_mean` and `set_p_target` to
  33,332, `set_idr_target` to 133,328 and `set_buf` to 166,660, without payback. The 40 pictures have 1,319,924 bytes,
  1.0 % less than the target. Two pictures of random samples at QP 10 took up to 5,562,397 clocks (95.4 %).
  With 4.3 MB each they are a test of speed far beyond Level 4.0.
- At 1280x720 with `clk` at 175 MHz we ran 9,120 pictures at 60 pictures/s with 3,888 clocks per luma line,
  the pace of a live source with 750 lines. No picture was late and no line waited.
- At 1280x720 with `clk` at 166.7 MHz and no pace we ran seven sequences with 9,301 pictures in all. The slowest
  picture took 2,418,029 clocks. The longest sequence, 9,120 pictures, ran at 69.7 pictures/s.

The runs at 1280x720 show the speed only. The SPS still signals Level 3.1, but 60 pictures/s need Level 3.2 and
69.7 pictures/s Level 4.2 (Table A-1).

## 9. Reference model

`model/` implements the encoder in Python. For the same pictures, types, numbers and settings it gives the same
bytes and reconstruction as the hardware. It checks picture sizes and numbering. The caller must keep R constant
during a refresh cycle. The model accepts even heights within the limits of section 3 and fills the last
macroblock row as in section 4. It needs Python 3.10 or later and NumPy. On a laptop a 1280x720 picture takes
about ten seconds and a 1920x1080 picture about 20 seconds.

### Command line

```sh
python3 -m pip install ./model
h264-model --size 1280x720 --frames 10 --qp 30 --chroma-qp-offset -6 --idr-period 10 in.yuv cqp.264 --recon rec.yuv
h264-model --size 1280x720 --bitrate 4M --fps 30 --idr-period 10 in.yuv rate.264
h264-model --size 1920x1080 in1080.yuv out1080.264 --recon rec1080.yuv
```

Use `--chroma-qp-offset` for a signed offset from -12 to 12. The default is 0. The limits in section 5 apply.

Without the installation, `python3 -m h264_model` in the directory `model` is the same command.

Give `--size` the width and height of the picture. The input has the planes Y, Cb, Cr of every picture (I420)
without gaps. `--recon` writes the reconstruction in the same form, with only the lines a decoder shows.
At 1920x1080 both files have 1080 luma lines and 540 lines per chroma plane for each picture.

The command counts `idr_pic_id` 0, 1, 2 and so on, modulo 16. With `--bitrate` it uses the settings of section 6
and prints them, for a clock of 100 MHz or that of `--clk`. A rate such as `--fps 30000/1001` is allowed.
`h264-model --help` lists all options.

The default IDR period is 10 without refresh and 0 with refresh. `--idr-period 0` gives one initial IDR.
With this period and rate control, the command uses the clip length for `N` without refresh. With refresh
it plans for no end and lowers the P target for the first 96 P pictures or until the clip ends. If this target
differs, the command prints it below the usual settings.

### In Python

```python
import numpy as np
from h264_model import encode_sequence

y = np.full((80, 128), 100, dtype=np.uint8)              # rows, columns
c = np.full((40, 64), 128, dtype=np.uint8)
frames = [(y, c, c), (y + 1, c, c), (y + 2, c, c)]       # Y, Cb, Cr of every picture
result = encode_sequence(frames, qp=30, idr_period=10, chroma_qp_offset=-6)

result.stream              # all bytes
result.pictures[1]         # the bytes of the second picture
result.reconstruction[1]   # its reconstruction: Y, Cb, Cr
```

`SequenceResult.reconstruction` holds all coded lines, just as the memory banks do. At 1920x1080 each
reconstruction has 1088 luma lines and 544 lines per chroma plane.

`encode_pictures` takes one request per picture with the values of the ports, for everything that the regular sequence does
not cover: other picture types, changes of the bit rate, left-out pictures.

```python
from dataclasses import replace
from h264_model import encode_pictures, picture_requests, rate_settings

requests = picture_requests(len(frames), qp=30, idr_period=10, rate=rate_settings(500_000, fps=30, idr_period=10))
requests[2] = replace(requests[2], frame_gap=2, rate=rate_settings(150_000, fps=30, idr_period=10))
result = encode_pictures(frames, requests)
```

A request has the fields `frame_is_p`, `frame_num`, `idr_pic_id`, `qp`, `rate` (`None`: constant QP), `frame_gap`,
`rc_reset`, `slice_rows`, `refresh_rows`, `drop` and `chroma_qp_offset`. Add `frame_` to the last four names for the
ports in section 4.

`encode_sequence` accepts `chroma_qp_offset` from -12 to 12. `PictureRequest` and `picture_requests` accept the
full signed port range, -16 to 15. All default to 0. The model limits and applies the offset as in section 5.

The model accepts a change of `qp` or a pulse of `rc_reset` only on an IDR picture. The hardware also accepts
`rc_reset` on a P picture.

`encode_sequence` uses the same schedule and targets as the command line. For your own schedule with no planned
end, call `rate_settings` with `idr_period` = 0. The result has the mean as its P target and four times the mean as its
IDR target. `picture_requests` uses the rate you give it for every picture. The function `payback_settings` returns
the same settings with the P target lowered by one cut of section 6:

```python
from h264_model import payback_settings

rate = rate_settings(500_000, fps=30, idr_period=0)
requests = picture_requests(len(frames), qp=30, idr_period=0, rate=rate, refresh_rows=1)
for i in range(1, min(len(requests), 97)):
    requests[i] = replace(requests[i], rate=payback_settings(rate))
result = encode_pictures(frames, requests)
```

After a change of the rate do not call it with the current settings, because the cuts keep their size. Take
`cut = max(0, int(rate.idr_target) - int(rate.mean)) // 96` from the settings `rate` of the IDR picture. As long as cuts
are left, use `replace(current, p_target=max(0, int(current.p_target) - cut))` with the current settings `current`.

### Where a decision is made

| File in `model/h264_model/` | Content |
|---|---|
| `sequence.py`, `picture.py` | pictures one after the other; the macroblocks of one picture |
| `quantisation.py` | limits on the offset and the mapping to chroma QP |
| `rows.py` | where slices begin, and the refreshed band |
| `intra_decision.py`, `intra_prediction.py` | choice of the intra modes; the predictions of the standard |
| `motion_search.py`, `motion_vectors.py` | search for the motion vector; the predicted vectors |
| `mode_decision.py` | inter or intra, and when a macroblock is skipped |
| `macroblock.py`, `transform.py`, `quantisation.py` | levels and reconstruction |
| `macroblock_syntax.py`, `cavlc.py`, `slice_header.py`, `parameter_sets.py`, `bitstream.py` | the bits |
| `deblocking.py` | the filter |
| `rate_control.py` | the rate control |

`python3 -m pytest model/tests` runs the unit tests of the model (`pip install "./model[test]"` installs pytest).
The tests that decode a stream use `ffmpeg`. Without that program on the `PATH` they are skipped.

## 10. Verify an integration

1. Run `make -C sim`. It shows that your tools take the source code.
   Expect ten lines beginning with `TEST PASS`, five for each top level module.
   `sim/tb_h264_enc_720p.sv` is also an example for every handshake.
2. The bytes of the stream do not depend on time. Latency, pauses and clock frequencies change when a byte comes, never
   its value. So for the same pictures, types, numbers and settings your design must produce exactly the stream of the
   reference model.
3. In a simulation of your design, use the parameters `W_MBS` = 8 and `H_MBS` = 5, send the six pictures of
   `sim/vectors/cqp_128x80.yuv` with QP 30, make pictures 0 and 3 IDR pictures with `idr_pic_id` 0 and 1, and compare with
   `sim/vectors/cqp_128x80.264`. Use offset 0. The `.txt` files give the settings for each picture.
   `sim/make_vectors.py` shows how to make vectors of your own. They cannot contain `rc_reset`; the script refuses it.
4. Do not switch off the assertions of the simulator, and do not define `SYNTHESIS`, which leaves most of them out. The
   source code has checks that stop the simulation when the memory breaks certain rules, for example with an answer
   that was not asked for.
5. Test what this package does not test for your design: the resets, a stream sink that pauses for longer than a picture, a
   source that pauses, and a memory under load from others.
6. In hardware, store `fault_vec` and `axi_fault`, count the pulses of `picture_done` and the transfers with `m_tlast`
   (`m_tvalid`, `m_tready` and `m_tlast` high), and watch `picture_cycles`. A decoder must take the stream without an
   error message.

Each top level module runs four 128x80 vectors and one 128x72 vector. `cqp_128x80` uses constant QP.
`rc_128x80` changes the bit rate and leaves out two source pictures. `refresh_128x80` combines slices, refresh
and dropping with rate control.

`chroma_128x80` uses QP 16 and offsets -12, +11 and -3 on IDR pictures 0, 2 and 4. Each following P picture
keeps the offset of its IDR picture, although its request has another value. Then a refresh cycle starts with
an offset of its own. An IDR picture at QP 10 has its offset limited. The last picture has rows with different
QPs under rate control.

`crop_128x72` has five pictures with rate control, three slices and dropping. The last refresh band covers
the short last row. The vector's `.yuv` file has only the input lines. Its `.rec.yuv` file has all coded lines.

The native run of `crop_128x72` uses `+line=425 +lines=80`. The bench option `+line` gives the clocks per
luma line. Zero selects random pauses. At a fixed pace the chroma line follows each even luma line at once.
`+lines` gives the number of luma line periods per picture including blanking. It defaults to the picture height.
A late line does not shift the schedule of later pictures. The line `TEST PASS` then also has the longest wait
from the due clock of a luma line to its first transfer. After a longer wait than `+max_wait` allows the test
fails. For the 1080p30 test in section 8 we used `+line=5185 +lines=1125`. The head of `sim/tb_h264_enc_720p.sv` lists
all options with their ranges. The bench refuses other values and text that is not a decimal number.

Run `make -C sim test_1080p` for two 1920x1080 pictures on `h264_enc_720p`. It first makes the vector
with Python 3.10 or later and NumPy, then simulates one IDR and one P picture at QP 30 with a slice in every
macroblock row. Together these steps took 2.5 to 4 minutes on a laptop.

Simulators: this release has been simulated with Verilator 5.054 and with Vivado's simulator 2025.2.1 (`sim/xsim.sh`).
Icarus Verilog 13.0 does not take the source code.

If you change the source code and use Vivado's simulator: when one pass of a `for` loop assigns the same element twice with
`<=`, version 2025.2.1 keeps the first value. The language, Verilator and Vivado's synthesis keep the last one. Write such
assignments with `if` and `else`.

### Tests of single modules

Run `make -C sim modules` from the repository root with Verilator 5.036 or later, Python 3.10 or later, NumPy,
pytest 7 or later and cocotb 2.0.1 or later. The cocotb runner finds `verilator` on `PATH`. The Makefile variable
`VERILATOR` selects the simulator for the other builds. Use `PYTHON` for the interpreter and `JOBS` for compiler processes.
You can also run `python3 -m pytest sim/modules` or give one file, for example
`python3 -m pytest sim/modules/test_bit_writer.py`. Each test builds its own top in `sim/build/modules/<module>`.
Use `make -C sim clean` to remove the builds.

| Module | Comparison |
|---|---|
| `bit_chunker` | Slices of a binary string, including the clock of the last write |
| `bit_writer` | Bytes and zero padding from the model's `BitWriter` |
| `expgolomb_ue`, `expgolomb_se` | Code and length from `BitWriter.ue` and `BitWriter.se` for all 16-bit inputs |
| `coeff_token_lut`, `total_zeros_lut`, `run_before_lut` | All entries and missing codes in `cavlc_tables` |
| `cavlc_block_gen` | Blocks from `cavlc.write_block` with overlapping input and output |
| `cavlc_merge64` | Concatenated input bits split into bytes and a final partial write |
| `mb_entropy_coder` | Data from `macroblock_syntax.Slice`, first-row counts, skip runs, header and residual lengths |
| `sps_rom` | SPS payloads from `parameter_sets.sps` for several sizes including 1920x1080 and all even bottom crops from 0 to 14 |
| `pps_rom` | PPS payloads from `parameter_sets.pps` for every QP from 0 to 51 and every offset from -12 to 12 |
| `slice_header_writer` | IDR and P bits from `slice_header.slice_header`, addresses, filter settings and timing |
| `slice_rows` | Row flags, refresh cycles and recovery counts from `rows.PictureRows` at heights of 3, 45 and 68 rows |
| `nal_packetizer` | Escaped payload and input consumption from `bitstream.nal` |
| `mb_field_ser` | Macroblock header from `macroblock_syntax.Slice` and skip run from `BitWriter` |
| `xform_rc` | Row data from `transform`, rounding, tags and early notice |
| `quant_lanes` | All QPs and scaling operations from `quantisation` |
| `qlevel_bank` | Two Python memories with lane masks, handoffs and ownership checks |
| `resid_stream` | Levels and pixels including masked inter luma and chroma DC levels of ±2040 at chroma QP 4 |
| `ring_builder` | Neighbour samples from `Edges.surround` and the model's ring positions |
| `eval_lanes` with `eval_engine` | `intra_decision.choose` for modes and SAD, `selected4` for rebuilt rows |
| `intra_predictor` | Luma and chroma rows from `intra_prediction.Edges` under backpressure |
| `row_context` | Three Python memories with synchronous reads before writes |
| `mv_context_pipe` | `predictors` for search, coding and skip with random slice starts and delayed decisions |
| `subpel_filters` | Whole and half samples from `interpolation.half_planes` and the four write schedules |
| `subpel_chroma` | Both planes at all 64 fractions from `interpolation.chroma_block` |
| `subpel_cost` | Three winners from `search` and `mvd_bits` with vector limits, ties and late weights |
| `subpel_sad_array` | NumPy differences for coarse, full, half and quarter passes with synchronous source reads |
| `subpel_sorter` | Ranked offsets from `motion_search._finalists` with tied costs and varying batch spacing |
| `subpel_rotator` | All 48 shifts, tags and zero fill against byte slices |
| `subpel_window` | Selected bytes, extra coarse samples and tags from a Python memory |
| `subpel_src` | Luma copies, simultaneous row reads, slot validity and cancellation |
| `subpel_planes` with `subpel_filters` | Half and quarter neighbours and final words from `Reference.block` |
| `subpel_pred_store` | Luma and chroma block order from `scan` and reads during writes |
| `inter_pred_store` | Both slots of a synchronous memory replayed under backpressure |
| `p16_subpel_search` with `subpel_ctrl` and `subpel_fetch` | `search` with and without limits, SAD and 96 words |
| `deblock_edge_pipe` | Luma and chroma lines from `deblocking._filter` for all strengths and QPs |
| `deblock_stream` with `deblock_engine` and `deblock_filter_ctrl` | `deblock` samples, chroma offsets and top edges |
| `ring_ram` | Bank boundaries, held reads and simultaneous reads and writes |
| `reg_slice2` | Two-word queue through stalls and simultaneous transfers |
| `axi_async_fifo` | Word order and two-edge visibility at four clock ratios |
| `bs_out_axis` | Access unit bytes and last flags, delayed completion, hold threshold and faults |
| `mem_burst_arbiter` | Round-robin grants and ordered read and write returns for three clients |
| `mem_burst_axi4` | Two clocks, AXI attributes, masked writes, readback, response errors and random delays |
| `mb_row_gate` | Two-block lookahead and row releases |
| `vid_in_strip_buffer` | Planar samples across circular wraps, row availability, invalid transfers, and resets and reads below the picture in a short last strip |
| `recon_writer` | Byte addresses and strobes against planar pictures, bank changes after all responses |
| `ref_window_cache` | Every burst of a picture, readiness, split bursts, commits during reads and all samples of every search. With 543 macroblock rows most searches check only their last beat of 16 bytes |
| `rate_ctrl` with `rate_ctrl_segram` | Row and slice QPs and buffer statistics from `rate_control.RateController` at five sizes from 4x3 to 126x65 and 16x512 macroblocks |
| `mb_source_stream` | Raster addresses for all bottom crops, grants, concurrent reads and release of four source slots |
| `ref_mb_source_stream` | Grants, `PictureRows` flags, refresh cycles, candidates, SAD and prediction reads |

The residual test connects the transform and quantiser to the stream through their unpacked arrays.
The evaluation test drives the lanes through the engine so that both preview and reconstruction use the ring builder.

## 11. Faults and what to do

| `fault_vec` | Main causes |
|---:|---|
| 0 | input buffer: a beat with a missing or an unexpected `s_tuser` or `s_tlast`. Or the encoder read or gave back samples that were not there |
| 1 | reference window: the encoder read before the window was ready, or a read did not end with its last beat |
| 2 | writer of the reconstruction: a wrong position or number of samples, or a picture that began before the one before was in the memory |
| 3 | byte FIFO: it overflowed, or a picture had no bytes |
| 4 | motion search: wrong order of the macroblocks, a missing answer from the reference window, or a prediction that was not complete |
| 5 | coefficient memory: a bank was passed on while it was in use |
| 6 | deblocking filter: wrong order or number of samples, or a motion vector outside the range of the search |
| 7 | reserved, always 0 |

From outside, a wrong video source sets bit 0. The encoder looks only at the markers `s_tuser` and `s_tlast`, and the
first beat with a missing or an unexpected one sets the bit. So it sees a lost or an extra beat at the next marker, and a
lost line or a wrong picture size at the start of the next picture at the latest. A source that stops in the middle of a
picture sets no bit. The memory can set bit 1, see below. Everything else in the table is a check of the encoder on itself. It stayed 0 in every simulation of
the whole encoder with a correct source and memory. Bits 4 to 6 can go low again, bits 0 to 3 stay high until reset; so
store the bits outside. After any fault reset the encoder and the memory side, and start with an IDR picture.

Errors of the memory set none of these bits, with one exception: a read beat whose `mem_rlast` is missing or too early
sets bit 1. A beat that never comes sets no bit, and the encoder waits for it. `h264_enc_720p_axi4` reports wrong
responses and IDs with `axi_fault` (section 4). In a simulation, an answer that was not asked for or a wrong `mem_rlast`
stops the run with a message. In hardware such an error can damage pictures, make the encoder wait for ever, or stay
unnoticed. Use a time limit on `picture_done`.

| Observation | Possible cause |
|---|---|
| Nothing comes after the first request | It was a P picture, or no samples arrive, or the memory does not answer. |
| `s_tready` stays low | This picture has not been requested, or the byte stream or the memory is blocked. |
| `picture_done` does not come any more | The memory owes an answer, `m_tready` stays low, or a fault is set. |
| IDR pictures are right, P pictures are damaged | The memory ignores the strobes, answers a write too early, or gives an answer from before a reset. |
| The colours are wrong | Cb and Cr are exchanged, or the chroma lines are in the wrong place. |
