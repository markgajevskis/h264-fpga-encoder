// Copyright 2026 Mark Gajevskis
// SPDX-License-Identifier: Apache-2.0

// h264_enc_720p encodes progressive 8-bit 4:2:0 video as H.264 Constrained Baseline.
// Version 1.4.0
//
// Each request sets slice spacing, refresh rows and whether to drop sparse inter luma levels.
// An IDR or refresh cycle start also sets the chroma QP offset until the next PPS.
//
// enc_system buffers input strips, codes whole rows in each slice and writes filtered pictures
// alternately to two reference banks. This wrapper checks the bank layout and registers qp.
// Use an even width of 4..126 and a height of 3..543 macroblocks, at most 8192 in total. For a height that is
// no multiple of 16 round H_MBS up and set CROP_BOTTOM to the lines too many, for 1080 lines 68 and 8.
// Send only the lines of the picture. The encoder repeats the last one, and the stream tells the decoder to
// cut the copies off. Both picture banks hold all coded lines.
//
// All ports use the rising edge of clk. Hold rst high for at least two edges with frame_start
// low. Reset memory transactions too. Discard partial pictures and restart with an IDR.
// Hold frame_start and its settings until frame_ready. On all valid/ready channels hold valid
// and data until both signals are high. Memory and output stalls can delay input acceptance.
//
// Send lines in groups of Y, interleaved CbCr, Y. At 1280x720 each line takes 640 transfers.
// The transfer with m_tlast and the picture_done pulse can occur in either order. Keep qp
// stable until both have occurred for every request. Use an IDR after setting a different qp.
//
// Return reads in command order, starting at least one clock after command acceptance.
// Complete writes in order with one mem_wresp_valid clock each, once later reads can see the
// written bytes. There is no response ready signal. Reference reads can follow picture_done.
`default_nettype none
module h264_enc_720p #(
    // Dimensions in macroblocks and byte addresses of the two picture banks.
    parameter int W_MBS = 80,
    parameter int H_MBS = 45,
    parameter logic [27:0] PIC0_BASE = 28'h000_0000,
    parameter logic [27:0] PIC1_BASE = 28'h020_0000,
    parameter int CROP_BOTTOM = 0                   // Coded luma lines below the picture, even, 0 to 14.
) (
    // Common clock and active-high synchronous reset.
    input  wire               clk,
    input  wire               rst,
    // One request can wait while another picture is coded. Count frame_num from zero modulo 16.
    input  wire               frame_start,
    output wire               frame_ready,
    input  wire               frame_is_p,           // 0 IDR, 1 P
    input  wire [9:0]         frame_slice_rows,     // Macroblock rows per slice, zero for no regular cuts.
    input  wire [9:0]         frame_refresh_rows,   // Intra rows per P picture, zero to stop the cycle.
    input  wire signed [4:0]  frame_chroma_qp_offset, // Sampled with the request, applied with a PPS.
    input  wire               frame_drop,           // Drop sparse unit levels in inter luma.
    input  wire [3:0]         frame_num,
    input  wire [3:0]         idr_pic_id,
    input  wire [5:0]         qp,
    // Sample frame_gap and set_* with the request. Targets, mean and buffer size are in bytes.
    input  wire [7:0]         frame_gap,            // Omitted source pictures since the last request.
    input  wire               set_cbr,              // Zero selects constant QP.
    input  wire [23:0]        set_mean,
    input  wire [23:0]        set_p_target,
    input  wire [23:0]        set_idr_target,
    input  wire [23:0]        set_buf,
    input  wire [5:0]         set_qp_min,
    input  wire [5:0]         set_qp_max,
    input  wire               rc_reset,             // Pulse to restart rate control on the next request.
    input  wire               st_clear,             // Clear counters and the buffer high-water mark.
    // AXI4-Stream input, first Y or Cb in bits 7:0. s_tuser marks picture start and s_tlast ends a line.
    input  wire               s_tvalid,
    output wire               s_tready,
    input  wire [15:0]        s_tdata,
    input  wire               s_tuser,
    input  wire               s_tlast,
    // Annex B output, one byte per transfer. m_tlast marks the last byte of a picture.
    output wire               m_tvalid,
    input  wire               m_tready,
    output wire [7:0]         m_tdata,
    output wire               m_tlast,
    // Burst commands use 16-byte aligned byte addresses. A high mem_cmd_we selects a write.
    output wire               mem_cmd_valid,
    input  wire               mem_cmd_ready,
    output wire               mem_cmd_we,
    output wire [27:0]        mem_cmd_addr,
    output wire [7:0]         mem_cmd_len,          // beats - 1
    // Write data follow the command. Strobe bit i enables byte i, lowest address in bits 7:0.
    output wire               mem_wdata_valid,
    input  wire               mem_wdata_ready,
    output wire [127:0]       mem_wdata,
    output wire [15:0]        mem_wstrb,
    output wire               mem_wlast,
    input  wire               mem_wresp_valid,
    // Read beats use the same byte order. Mark the final beat of each burst with mem_rlast.
    input  wire               mem_rdata_valid,
    output wire               mem_rdata_ready,
    input  wire [127:0]       mem_rdata,
    input  wire               mem_rlast,
    // picture_done marks memory completion. picture_cycles measures from the first input beat
    // to completion and is valid one clock later. boundary_cycles measures to the next core start.
    output wire               picture_done,
    output wire [15:0]        commit_count,
    output wire [23:0]        picture_cycles,
    output wire               picture_cycles_valid,
    output wire [23:0]        boundary_cycles,
    output wire               boundary_cycles_valid,
    // Maximum gap between successive grants within a picture, using 16-bit intervals, and fault flags.
    output wire [15:0]        max_mb_cycles,
    output wire [7:0]         fault_vec,
    // Rate control reports buffer fullness and peak, picture bytes and target, row QPs and counters.
    output wire [23:0]        st_f,
    output wire [23:0]        st_f_hwm,
    output wire [23:0]        st_pic_bytes,
    output wire [23:0]        st_target,
    output wire [5:0]         st_start_qp,
    output wire [5:0]         st_qp_lo,
    output wire [5:0]         st_qp_hi,
    output wire [15:0]        st_rows_at_max,
    output wire [15:0]        st_guard,
    output wire [15:0]        st_overflow
);

    // ---- Parameter checks ----
    if (W_MBS < 4 || W_MBS > 126 || W_MBS % 2 != 0) begin : g_width
        $fatal(1, "h264_enc_720p: W_MBS is %0d, not an even number from 4 to 126", W_MBS);
    end
    if (H_MBS < 3 || H_MBS > 543) begin : g_height
        $fatal(1, "h264_enc_720p: H_MBS is %0d, not a number from 3 to 543", H_MBS);
    end
    if (64'(W_MBS) * 64'(H_MBS) > 64'd8192) begin : g_area
        $fatal(1, "h264_enc_720p: %0d x %0d macroblocks are more than 8192", W_MBS, H_MBS);
    end
    if (CROP_BOTTOM < 0 || CROP_BOTTOM > 14 || CROP_BOTTOM % 2 != 0) begin : g_crop
        $fatal(1, "h264_enc_720p: CROP_BOTTOM is %0d, not an even number from 0 to 14", CROP_BOTTOM);
    end
    // Each bank needs 256 Y bytes and 64 bytes per chroma plane per macroblock.
    // Wide sums expose a bank end beyond the 28-bit address range.
    localparam longint BANK_BYTES = 64'(W_MBS) * 64'(H_MBS) * 64'd384;
    localparam longint B0 = 64'(PIC0_BASE), B1 = 64'(PIC1_BASE);
    if (PIC0_BASE[3:0] != 4'd0 || PIC1_BASE[3:0] != 4'd0) begin : g_bank_align
        $fatal(1, "h264_enc_720p: PIC0_BASE and PIC1_BASE must be multiples of 16");
    end
    if (B0 + BANK_BYTES > B1 && B1 + BANK_BYTES > B0) begin : g_bank_overlap
        $fatal(1, "h264_enc_720p: the picture banks of %0d bytes overlap", BANK_BYTES);
    end
    if (B0 + BANK_BYTES > 64'h1000_0000 || B1 + BANK_BYTES > 64'h1000_0000) begin : g_bank_end
        $fatal(1, "h264_enc_720p: a picture bank ends above the 28-bit address range");
    end

    // Limit the QP to 10..51 to keep levels within the Baseline coding range.
    localparam logic [5:0] QP_LOW  = 6'd10;
    localparam logic [5:0] QP_HIGH = 6'd51;
    logic [5:0] qp_q;
    always_ff @(posedge clk) qp_q <= qp < QP_LOW ? QP_LOW : qp > QP_HIGH ? QP_HIGH : qp;

    enc_system #(
        .W_MBS(W_MBS), .H_MBS(H_MBS), .PIC0_BASE(PIC0_BASE), .PIC1_BASE(PIC1_BASE), .CROP_BOTTOM(CROP_BOTTOM)
    ) u_system (
        .clk(clk), .rst(rst),
        .frame_start(frame_start), .frame_ready(frame_ready), .frame_is_p(frame_is_p),
        .frame_num(frame_num), .idr_pic_id(idr_pic_id),
        .base_qp(qp_q),
        .frame_slice_rows(frame_slice_rows), .frame_refresh_rows(frame_refresh_rows), .frame_drop(frame_drop),
        .frame_chroma_qp_offset(frame_chroma_qp_offset),
        .frame_gap(frame_gap), .set_cbr(set_cbr), .set_mean(set_mean),
        .set_p_target(set_p_target), .set_idr_target(set_idr_target), .set_buf(set_buf),
        .set_qp_min(set_qp_min), .set_qp_max(set_qp_max),
        .rc_reset(rc_reset), .st_clear(st_clear),
        .s_tvalid(s_tvalid), .s_tready(s_tready), .s_tdata(s_tdata),
        .s_tuser(s_tuser), .s_tlast(s_tlast),
        .m_tvalid(m_tvalid), .m_tready(m_tready), .m_tdata(m_tdata), .m_tlast(m_tlast),
        .mem_cmd_valid(mem_cmd_valid), .mem_cmd_ready(mem_cmd_ready), .mem_cmd_we(mem_cmd_we),
        .mem_cmd_addr(mem_cmd_addr), .mem_cmd_len(mem_cmd_len),
        .mem_wdata_valid(mem_wdata_valid), .mem_wdata_ready(mem_wdata_ready),
        .mem_wdata(mem_wdata), .mem_wstrb(mem_wstrb), .mem_wlast(mem_wlast),
        .mem_wresp_valid(mem_wresp_valid),
        .mem_rdata_valid(mem_rdata_valid), .mem_rdata_ready(mem_rdata_ready),
        .mem_rdata(mem_rdata), .mem_rlast(mem_rlast),
        .picture_done(picture_done), .commit_count(commit_count),
        .picture_cycles(picture_cycles), .picture_cycles_valid(picture_cycles_valid),
        .boundary_cycles(boundary_cycles), .boundary_cycles_valid(boundary_cycles_valid),
        .max_mb_cycles(max_mb_cycles), .fault_vec(fault_vec),
        .st_f(st_f), .st_f_hwm(st_f_hwm), .st_pic_bytes(st_pic_bytes), .st_target(st_target),
        .st_start_qp(st_start_qp), .st_qp_lo(st_qp_lo), .st_qp_hi(st_qp_hi),
        .st_rows_at_max(st_rows_at_max), .st_guard(st_guard), .st_overflow(st_overflow)
    );
endmodule
`default_nettype wire
