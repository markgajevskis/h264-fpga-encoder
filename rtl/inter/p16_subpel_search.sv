// Copyright 2026 Mark Gajevskis
// SPDX-License-Identifier: Apache-2.0

// Find a P16x16 motion vector and store its luma and chroma prediction.
// Compare subsampled luma at whole offsets -16..16 by -4..4. Compare all 256 samples
// for zero and the four best nonzero offsets. Include the estimated vector bit cost
// from this point on. Refine first at half samples, then at quarter samples.
// Four lanes per direction compare the eight neighbours in parallel. The final pass
// writes one four-sample word per clock for luma and up to one for chroma.
//
// Pulse start with limit_mv and coordinates while idle, outside frame_start and the following clock.
// With the source buffered, the first cache request follows start by four clocks. Otherwise
// the search waits for the source copy. Relative to that request the search captures the
// predictor at +2 and the first valid lambda at or after +8. With no waits done pulses at +656.
// A late lambda or unavailable predictor slot can extend the search.
// Ignore results at frame_start. A fault holds the unit busy until frame_start or reset.
`default_nettype none

module p16_subpel_search #(
    parameter int W_MBS = 80,
    parameter int H_MBS = 45,
    localparam int FINALISTS = 4,
    localparam int MB_X_W = ($clog2(W_MBS) > 1) ? $clog2(W_MBS) : 1,
    localparam int MB_Y_W = ($clog2(H_MBS) > 1) ? $clog2(H_MBS) : 1
) (
    input  wire                    clk,
    input  wire                    rst,
    input  wire                    frame_start,
    // The target identifies one macroblock. Only done makes its result usable.
    input  wire                    start,
    input  wire                    limit_mv,
    input  wire [MB_X_W-1:0]       target_mb_x,
    input  wire [MB_Y_W-1:0]       target_mb_y,
    output logic                   busy,
    output logic                   done,
    output logic                   fault,
    // A ready source slot permits 64 luma reads. Return four samples one clock after each address.
    // The next macroblock occupies the next slot modulo four.
    input  wire                    next_bundle_ready,
    input  wire                    src_bundle_ready,
    input  wire [1:0]              src_slot,
    output logic [1:0]             current_rd_slot,
    output logic [3:0]             current_rd_row,
    output logic [3:0]             current_rd_first,
    input  wire [31:0]             current_rd_data,
    // The cache must return a 16-byte beat one clock after every valid request.
    output logic                   ref_rd_valid,
    output logic [1:0]             ref_rd_plane,
    output logic [MB_Y_W+3:0]      ref_rd_row,
    output logic [MB_X_W-1:0]      ref_rd_col,
    output logic                   ref_rd_last,
    input  wire                    ref_rd_data_valid,
    input  wire [127:0]            ref_rd_beat,
    // Supply the registered search predictor. Return the winner for the next left neighbour.
    output logic signed [7:0]      left_searched_mv_x,
    output logic signed [5:0]      left_searched_mv_y,
    input  wire signed [15:0]      query_mvp_x,
    input  wire signed [15:0]      query_mvp_y,
    // Bit weight for this macroblock, valid with mv_lambda_valid.
    input  wire                    mv_lambda_valid,
    input  wire [6:0]              mv_lambda,
    // Keep the offered slot free and stable through pred_fill_start, then reserve it for this result.
    input  wire                    target_slot,
    input  wire                    slot_free,
    output logic                   pred_fill_start,
    // Winning vector in quarter samples and its luma SAD without the bit cost.
    output logic signed [15:0]     selected_mv_x_qpel,
    output logic signed [15:0]     selected_mv_y_qpel,
    output logic [16:0]            selected_p16_y_sad,
    // Read {slot, word} every clock. Data follows by one clock.
    input  wire [7:0]              pred_rd_addr,
    output logic [31:0]            pred_rd_data
);
    localparam int K = FINALISTS;
    localparam int TAG_W = 21;
    localparam int PW = 2;
    localparam int N = 5;
    localparam int LN = 4;

    if (W_MBS % 2 != 0 || W_MBS < 4) begin : g_w_mbs
        $fatal(1, "p16_subpel_search: width %0d must be even and at least four macroblocks", W_MBS);
    end

    // ---- Pipeline connections ----
    // Tags keep the requested position and operation aligned with each reference row.
    logic              fetch_clear, fetch_start, fetch_fault;
    logic [MB_X_W-1:0] fetch_mb_x;
    logic [MB_Y_W-1:0] fetch_mb_y;
    logic              win_wr_en;
    logic [5:0]        win_wr_addr;
    logic [2:0]        win_wr_col;
    logic [127:0]      win_wr_data;
    logic              win_clear, win_rd_en, win_rd_valid;
    logic [5:0]        win_rd_addr;
    logic [TAG_W-1:0]  win_rd_tag, win_tag;
    logic [639:0]      win_rd_data;
    logic              rot_valid;
    logic [175:0]      rot_bytes;
    logic [8:0]        rot_tag;
    logic              src_clear, copy_start, copy_buf, copy_done, src_buf, src_ok;
    logic [1:0]        copy_slot, buf_valid;
    logic [3:0]        src_rd_row;
    logic [127:0]      src_row;
    logic              sad_clear, sorter_clear, cost_mb_start;
    logic [63:0]       win_side;
    logic              hq_en, hq_valid;
    logic              dec_valid, full_valid, ref_valid, ref_stage;
    logic [5:0]        dec_batch;
    logic [125:0]      dec_sads;
    logic [3:0]        full_index;
    logic [16:0]       full_sad;
    logic [135:0]      ref_sads;
    logic              list_final;
    logic [K*6-1:0]    fin_dx;
    logic [K*4-1:0]    fin_dy;
    logic              mvp_arm, lambda_arm;
    logic signed [15:0] mvp_x, mvp_y;
    logic              pel_valid, half_valid, final_valid;
    logic signed [15:0] pel_mv_x, pel_mv_y, half_mv_x, half_mv_y, final_mv_x, final_mv_y;
    logic [16:0]       final_sad;
    logic              g_we, b_we, h_we, j_we;
    logic [PW-1:0]     g_half, b_half, h_half, j_half;
    logic [4:0]        g_row, b_row, h_row, j_row;
    logic [8*N-1:0]  g_data, b_data, h_data, j_data;
    logic              pass_start, pass_final;
    logic signed [2:0] pass_x, pass_y;
    logic              pl_ref_valid, pl_ref_stage;
    logic [5:0]        pl_ref_ord;
    logic [1:0]        pl_ref_col;
    logic [255:0]      half_rows;
    logic [64*LN-1:0]  quarter_avg;
    logic [3:0]        luma_we, luma_row;
    logic [31:0]       luma_data;
    logic [2:0]        chroma_frac_x, chroma_frac_y;
    logic [1:0]        chroma_we;
    logic              chroma_plane;
    logic [2:0]        chroma_row;
    logic [31:0]       chroma_data;
    logic              luma_en, chroma_en, wr_slot, in_reset;
    logic              fetch_rd_valid, fetch_rd_last;

    // ---- Search control ----
    // The cost unit uses the query predictor while the controller schedules its capture.
    assign mvp_x = query_mvp_x;
    assign mvp_y = query_mvp_y;

    subpel_ctrl #(.W_MBS(W_MBS), .H_MBS(H_MBS)) u_ctrl (
        .clk, .rst, .frame_start,
        .start, .target_mb_x, .target_mb_y, .busy, .done, .fault,
        .next_bundle_ready, .src_bundle_ready, .src_slot,
        .mvp_arm, .lambda_arm,
        .target_slot, .slot_free, .pred_fill_start,
        .selected_mv_x_qpel, .selected_mv_y_qpel, .selected_p16_y_sad,
        .left_searched_mv_x, .left_searched_mv_y,
        .fetch_clear, .fetch_start, .fetch_mb_x, .fetch_mb_y, .fetch_fault,
        .win_clear, .win_rd_en, .win_rd_addr, .win_rd_tag,
        .src_clear, .copy_start, .copy_slot, .copy_buf, .copy_done, .buf_valid, .src_buf,
        .sad_clear, .sorter_clear, .cost_mb_start,
        .list_final, .fin_dx, .fin_dy,
        .pel_valid, .pel_mv_x, .pel_mv_y, .half_valid, .half_mv_x, .half_mv_y,
        .final_valid, .final_mv_x, .final_mv_y, .final_sad,
        .hq_en, .pass_start, .pass_final, .pass_x, .pass_y,
        .chroma_frac_x, .chroma_frac_y,
        .luma_we_raw(luma_we), .chroma_we_raw(chroma_we), .luma_en, .chroma_en, .wr_slot, .in_reset
    );

    // ---- Reference samples ----
    // The window and rotator each take two clocks. Whole-sample commands leave the tag
    // at the window output. Only filter and chroma control fields travel through the rotator.
    subpel_fetch #(.W_MBS(W_MBS), .H_MBS(H_MBS)) u_fetch (
        .clk, .rst, .clear(fetch_clear), .start(fetch_start),
        .target_mb_x(fetch_mb_x), .target_mb_y(fetch_mb_y),
        .fault(fetch_fault),
        .ref_rd_valid(fetch_rd_valid), .ref_rd_plane, .ref_rd_row, .ref_rd_col,
        .ref_rd_last(fetch_rd_last), .ref_rd_data_valid, .ref_rd_beat,
        .win_wr_en, .win_wr_addr, .win_wr_col, .win_wr_data
    );

    // Suppress pending requests while the search resets or discards the preceding picture.
    assign ref_rd_valid = fetch_rd_valid && !in_reset && !fetch_clear;
    assign ref_rd_last = ref_rd_valid && fetch_rd_last;

    subpel_window #(.TAG_W(TAG_W)) u_window (
        .clk, .rst, .clear(win_clear),
        .wr_en(win_wr_en), .wr_addr(win_wr_addr), .wr_col(win_wr_col), .wr_data(win_wr_data),
        .rd_en(win_rd_en), .rd_addr(win_rd_addr), .rd_tag(win_rd_tag),
        .rd_valid(win_rd_valid), .rd_data(win_rd_data), .rd_tag_out(win_tag)
    );

`ifndef SYNTHESIS
    // Check that shifts above 41 belong to filter requests.
    always_ff @(posedge clk)
        if (!rst && !in_reset && win_rd_valid && !win_tag[19] && win_tag[5:0] > 6'd41)
            $fatal(1, "p16_subpel_search: non-region shift %0d exceeds 41", win_tag[5:0]);
`endif
    subpel_rotator #(.TAG_W(9)) u_rotator (
        .clk, .rst, .in_valid(win_rd_valid), .in_row(win_rd_data), .in_shift(win_tag[5:0]),
        .in_tag({win_tag[6], win_tag[20], win_tag[19], win_tag[17], win_tag[16:12]}),
        .out_valid(rot_valid), .out_bytes(rot_bytes), .out_tag(rot_tag)
    );

    // ---- SAD and cost comparisons ----
    // The SAD array shares a full source row across groups. The sorter ranks offsets by coarse SAD.
    subpel_src u_src (
        .clk, .rst, .clear(src_clear),
        .copy_start, .copy_slot, .copy_buf,
        .copy_done, .buf_valid,
        .current_rd_slot, .current_rd_row, .current_rd_first, .current_rd_data,
        .rd_buf(src_buf), .rd_row(src_rd_row), .rd_data(src_row), .rd_ok(src_ok)
    );

    // The ninth offset at dx = 16 takes every other sample directly from the window.
    for (genvar a = 0; a < 8; a++) begin : g_side
        assign win_side[8*a +: 8] = win_rd_data[8*(48 + 2*a) +: 8];
    end
    assign hq_valid = pl_ref_valid && hq_en;

    subpel_sad_array u_sad (
        .clk, .rst, .clear(sad_clear),
        .cmd_valid(win_rd_valid && win_tag[18] && !in_reset), .cmd_full(win_tag[17]), .cmd_row(win_tag[15:12]),
        .cmd_index(win_tag[11:6]), .win_side, .rot_bytes,
        .hq_valid, .hq_stage(pl_ref_stage), .hq_ordinal(pl_ref_ord), .hq_col(pl_ref_col),
        .half_rows, .quarter_avg,
        .src_rd_row, .src_row, .src_ok,
        .dec_valid, .dec_batch, .dec_sads, .full_valid, .full_index, .full_sad,
        .ref_valid, .ref_stage, .ref_sads
    );

    subpel_sorter u_sorter (
        .clk, .rst, .clear(sorter_clear), .dec_valid, .dec_batch, .dec_sads,
        .list_final, .fin_dx, .fin_dy
    );

    // Keep the row limit until the source copy lets the cost pipeline start.
    logic limit_mv_q;
    always_ff @(posedge clk)
        if (start) limit_mv_q <= limit_mv;

    subpel_cost u_cost (
        .limit_mv(limit_mv_q),
        .clk, .rst, .mb_start(cost_mb_start),
        .mvp_arm, .mvp_x, .mvp_y,
        .lambda_arm, .lambda_valid(mv_lambda_valid), .mb_lambda(mv_lambda),
        .list_final, .list_dx(fin_dx), .list_dy(fin_dy),
        .full_valid, .full_index, .full_sad, .ref_valid, .ref_stage, .ref_sads,
        .pel_valid, .pel_mv_x, .pel_mv_y,
        .half_valid, .half_mv_x, .half_mv_y,
        .final_valid, .final_mv_x, .final_mv_y, .final_sad
    );

    // ---- Refinement and prediction ----
    // A region tag carries the phase in bits 8 and 5. A chroma tag uses bits 5 and 4 for
    // plane and half. Gate each store write with the controller's reservation and timing checks.
    subpel_filters u_filters (
        .clk, .rst, .rg_valid(rot_valid && rot_tag[6]), .rg_phase(PW'({rot_tag[8], rot_tag[5]})), .rg_row(rot_tag[4:0]),
        .rg_bytes(rot_bytes),
        .g_we, .g_row, .g_half, .g_data, .b_we, .b_row, .b_half, .b_data,
        .h_we, .h_row, .h_half, .h_data, .j_we, .j_row, .j_half, .j_data
    );

    subpel_planes u_planes (
        .clk, .rst,
        .g_we, .g_row, .g_half, .g_data, .b_we, .b_row, .b_half, .b_data,
        .h_we, .h_row, .h_half, .h_data, .j_we, .j_row, .j_half, .j_data,
        .pass_start, .pass_final, .pass_x, .pass_y,
        .ref_valid(pl_ref_valid), .ref_stage(pl_ref_stage), .ref_ord(pl_ref_ord), .ref_col(pl_ref_col),
        .half_rows, .quarter_avg,
        .luma_we, .luma_row, .luma_data
    );

    subpel_chroma u_chroma (
        .clk, .rst, .frac_x(chroma_frac_x), .frac_y(chroma_frac_y),
        .in_valid(rot_valid && rot_tag[7]), .in_plane(rot_tag[5]), .in_half(rot_tag[4]), .in_row(rot_tag[3:0]),
        .in_bytes(rot_bytes[39:0]),
        .chroma_we, .chroma_plane, .chroma_row, .chroma_data
    );

    subpel_pred_store u_store (
        .clk, .rst, .wr_slot,
        .luma_we(luma_we & {4{luma_en}}), .luma_row, .luma_data,
        .chroma_we(chroma_we & {2{chroma_en}}), .chroma_plane, .chroma_row, .chroma_data,
        .pred_rd_addr, .pred_rd_data
    );
endmodule

`default_nettype wire
