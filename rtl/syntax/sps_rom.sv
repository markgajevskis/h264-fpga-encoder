// Copyright 2026 Mark Gajevskis
// SPDX-License-Identifier: Apache-2.0

// sps_rom emits the H.264 sequence parameter set (SPS) payload, including trailing bits.
// The coded dimensions and CROP_BOTTOM, the luma lines that a decoder cuts off at the bottom,
// determine the bytes at elaboration. The SPS selects Constrained Baseline, progressive
// frames, four-bit frame numbers, picture order count type 2 and one reference picture.
// The level follows from the coded dimensions alone, not from any rate.
//
// Pulse start while idle or on done. Take N_BYTES consecutive bytes starting one clock
// later. There is no ready input. The counter continues after the last byte and pulses
// done at DONE_AT clocks from start. At 80 by 45 macroblocks without cropping, clocks 1..8
// carry 0x42C01FDA014016E4 and done pulses at clock 21.

`default_nettype none

module sps_rom #(
    parameter int W_MBS = 80,
    parameter int H_MBS = 45,
    parameter int CROP_BOTTOM = 0
) (
    // Rising-edge clock and synchronous reset.
    input  wire        clk,
    input  wire        rst,

    // Request and completion pulses.
    input  wire        start,
    output logic       done,

    // Unescaped payload, most significant byte first.
    output logic       wr_valid,
    output logic [7:0] wr_data
);

    // ---- Level selection ----
    // H.264 Table A-1 limits the macroblocks of a picture to MaxFS. In addition neither
    // dimension may exceed sqrt(8 * MaxFS) macroblocks.
    localparam longint W = 64'(W_MBS), H = 64'(H_MBS);
    function automatic bit fits(input longint max_fs);
        fits = (W * H <= max_fs) && (W * W <= 8 * max_fs) && (H * H <= 8 * max_fs);
    endfunction

    // The lowest level from 1.1 on that allows these dimensions, or 0.
    localparam int LEVEL_IDC =
        fits(396)   ? 11 :
        fits(792)   ? 21 :
        fits(1620)  ? 22 :
        fits(3600)  ? 31 :
        fits(5120)  ? 32 :
        fits(8192)  ? 40 :
        fits(8704)  ? 42 :
        fits(22080) ? 50 :
        fits(36864) ? 51 : 0;

    // ---- Payload construction ----
    // Unsigned Exp-Golomb coding prefixes the binary value v + 1 with one zero for
    // every bit below its leading one.
    function automatic int unsigned ue_bit_len(input int unsigned v);
        int unsigned code_num;
        int unsigned msb_idx;
        begin
            code_num = v + 1;
            msb_idx  = 0;
            for (int b = 0; b < 32; b = b + 1)
                if (code_num[b]) msb_idx = b;
            ue_bit_len = 2 * msb_idx + 1;
        end
    endfunction

    // Profile 66, constraint flags 0 and 1 set, two reserved zero bits and level_idc.
    localparam logic [23:0] HDR_CODE = {8'd66, 6'b110000, 2'b00, LEVEL_IDC[7:0]};
    localparam int unsigned HDR_N = 24;
    // Sequence zero, log2_max_frame_num_minus4 zero, order type 2, one reference and no gaps.
    localparam logic [8:0] MID_CODE = 9'b110110100;
    localparam int unsigned MID_N = 9;
    localparam int unsigned W_UE_N = ue_bit_len(W_MBS - 1);
    localparam int unsigned H_UE_N = ue_bit_len(H_MBS - 1);
    // The end selects frames only, direct 8x8 inference, cropping or not and no video usability
    // information. Its last one is the stop bit. Cropping has four offsets: zero for left, right and
    // top, and the bottom offset in steps of two luma lines. Pad with zeros.
    localparam int unsigned CROP_UE_N = ue_bit_len(CROP_BOTTOM / 2);
    localparam int unsigned END_N = CROP_BOTTOM == 0 ? 5 : 6 + CROP_UE_N + 2;
    localparam int unsigned END_CODE = CROP_BOTTOM == 0 ? 32'b11001 :
        (32'b111111 << (CROP_UE_N + 2)) | (32'(CROP_BOTTOM / 2 + 1) << 2) | 32'b01;
    localparam int unsigned BITS_BEFORE_PAD = HDR_N + MID_N + W_UE_N + H_UE_N + END_N;
    localparam int unsigned PAD_N  = (8 - (BITS_BEFORE_PAD % 8)) % 8;
    localparam int unsigned TAIL_N = END_N + PAD_N;
    localparam int unsigned TAIL_CODE = END_CODE << PAD_N;
    localparam int unsigned RBSP_BITS = BITS_BEFORE_PAD + PAD_N;
    localparam int unsigned N_BYTES = RBSP_BITS / 8;

    // Schedule completion separately from byte output. Round each of the five field
    // lengths up to whole bytes before summing the clock counts.
    localparam int unsigned DONE_AT = 1 +
        (2 + (HDR_N + 7) / 8) + (2 + (MID_N + 7) / 8) +
        (2 + (W_UE_N + 7) / 8) + (2 + (H_UE_N + 7) / 8) +
        (2 + (TAIL_N + 7) / 8);
    localparam int CNT_W = $clog2(DONE_AT + 1);
    localparam int N_CNT = 1 << CNT_W;

    // Each dimension code has odd length, at most 27 bits under the field width check.
    // The field limits give a conservative bound of 24 + 9 + 2*27 + 5 bits before padding, with
    // cropping 10 more.
    localparam int MAX_BYTES = CROP_BOTTOM == 0 ? 12 : 13;
    localparam int RW = 8 * MAX_BYTES;

    // Pack the raw byte sequence payload (RBSP) with byte zero at the high end.
    function automatic logic [RW-1:0] rbsp_left();
        logic [RW-1:0] v;
        v = '0;
        v = (v << HDR_N) | RW'(HDR_CODE);
        v = (v << MID_N) | RW'(MID_CODE);
        v = (v << W_UE_N) | RW'(W_MBS);   // Coding dimension minus one stores the dimension itself.
        v = (v << H_UE_N) | RW'(H_MBS);
        v = (v << TAIL_N) | RW'(TAIL_CODE);
        return v << (RW - RBSP_BITS);
    endfunction
    localparam logic [RW-1:0] RBSP_LEFT = rbsp_left();

    // Reject invalid dimensions and fields that exceed the table limits.
    if (W_MBS < 1 || H_MBS < 1) begin : g_bad_size
        $fatal(1, "sps_rom: dimensions must be positive (got %0d x %0d macroblocks)", W_MBS, H_MBS);
        invalid_sps_dimensions reject();
    end
    if (LEVEL_IDC == 0) begin : g_bad_level
        $fatal(1, "sps_rom: %0d x %0d macroblocks exceed the limits of Level 5.1", W_MBS, H_MBS);
        invalid_sps_level reject();
    end
    if (CROP_BOTTOM < 0 || CROP_BOTTOM > 14 || CROP_BOTTOM % 2 != 0) begin : g_bad_crop
        $fatal(1, "sps_rom: cannot cut off %0d lines, only an even number up to 14", CROP_BOTTOM);
        invalid_sps_crop reject();
    end
    if (W_UE_N > 28 || H_UE_N > 28) begin : g_bad_field
        $fatal(1, "sps_rom: dimension code exceeds 28 bits");
        invalid_sps_field_width reject();
    end
    if (N_BYTES > MAX_BYTES) begin : g_bad_table
        $fatal(1, "sps_rom: %0d RBSP bytes exceed the %0d-byte table", N_BYTES, MAX_BYTES);
        invalid_sps_table_size reject();
    end

    // ---- Byte output ----
    // Entry k supplies the byte for clock k after start. Index zero and the wait clocks
    // after N_BYTES carry no valid data.
    logic [7:0] rom [N_CNT];
    always_comb begin
        for (int k = 0; k < N_CNT; k++) begin
            if (k >= 1 && k <= N_BYTES)
                rom[k] = RBSP_LEFT[RW - 8 * k +: 8];
            else
                rom[k] = 8'h00;
        end
    end

    logic [CNT_W-1:0] cnt_q, cnt_n;
    logic accept;
    always_comb begin
        done = (cnt_q == CNT_W'(DONE_AT));
        accept = start && ((cnt_q == '0) || done);
        if (accept)
            cnt_n = CNT_W'(1);
        else if ((cnt_q == '0) || done)
            cnt_n = '0;
        else
            cnt_n = cnt_q + CNT_W'(1);
    end

    always_ff @(posedge clk) begin
        if (rst) begin
            cnt_q    <= '0;
            wr_valid <= 1'b0;
            wr_data  <= 8'h00;
        end else begin
            cnt_q    <= cnt_n;
            wr_valid <= (cnt_n != '0) && (cnt_n <= CNT_W'(N_BYTES));
            wr_data  <= rom[cnt_n];
        end
    end
endmodule

`default_nettype wire
