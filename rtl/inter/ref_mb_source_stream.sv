// Copyright 2026 Mark Gajevskis
// SPDX-License-Identifier: Apache-2.0

// Supply source macroblocks in raster order and search every P-picture block.
// The row plan masks top neighbours at slice starts. A refreshed block keeps its search
// result for the next predictor and gives the engine no inter candidate.
// Hold both row counts throughout the picture. At frame_start sample the picture type
// and base QP, free all granted slots and discard unfinished work.
// An I picture needs only a source block. For a P picture, start searching as soon as the source
// and reference are ready. The core supplies the predictor using the preceding search result
// for the left neighbour. The final pass waits for the predictor slot selected by index parity.
//
// With a buffered source and no waits, search completion follows search_start by 660 clocks.
// Completion publishes the vector, luma SAD and predictor for a grant from the next clock.
// Hold src_req with matching coordinates and index until src_valid. A grant advances the raster
// position and gives the core the source slot and, in a P picture, the predictor slot.
// The lookahead flags follow the last grant of a row by one clock, so leave a clock before the next grant.
// Release each slot explicitly after its last use. The next search can run during these reads.
// Pulse p_decided once per candidate after its grant and before the next grant, on a separate clock.
// A decision does not release a slot.

`default_nettype none

(* use_dsp = "no" *)
module ref_mb_source_stream #(
    parameter int W_MBS = 80,
    parameter int H_MBS = 45,
    localparam int N_MBS = W_MBS * H_MBS,
    localparam int MB_X_W = ($clog2(W_MBS) > 1) ? $clog2(W_MBS) : 1,
    localparam int MB_Y_W = ($clog2(H_MBS) > 1) ? $clog2(H_MBS) : 1,
    localparam int MB_IDX_W = ($clog2(N_MBS) > 1) ? $clog2(N_MBS) : 1,
    localparam int CTR_W = MB_IDX_W + 1,
    localparam int LUMA_W = W_MBS * 16,
    localparam int LUMA_H = H_MBS * 16,
    localparam int CHROMA_W = LUMA_W / 2,
    localparam int CHROMA_H = LUMA_H / 2,
    localparam int Y_BYTES = LUMA_W * LUMA_H,
    localparam int C_BYTES = CHROMA_W * CHROMA_H,
    localparam int FRAME_WORDS = (Y_BYTES + 2 * C_BYTES) / 4,
    localparam int REF_AW = ($clog2(FRAME_WORDS) > 1) ?
                            $clog2(FRAME_WORDS) : 1,
    localparam int YA = $clog2(LUMA_W * LUMA_H),
    localparam int CA = $clog2(CHROMA_W * CHROMA_H)
) (
    // Query the core for the current column. It registers the predictor for the search.
    output wire [MB_X_W-1:0] mv_query_mb_x,
    output wire mv_query_has_top,

    input wire signed [15:0] mv_query_mvp_x, mv_query_mvp_y,
    // The last search winner supplies the left vector except at the start of a row.
    output wire signed [7:0] mv_query_left_mv_x,
    output wire signed [5:0] mv_query_left_mv_y,
    input  wire                   clk,
    input  wire                   rst,
    // Picture controls and the QP presented with a source grant.
    input  wire                   frame_start,
    input  wire                   frame_is_p,
    input  wire [9:0]             frame_slice_rows,
    input  wire [9:0]             frame_refresh_rows,
    output slice_rows_pkg::row_flags_t src_flags,
    output wire                   cycle_start,
    output wire [4:0]             recovery_count,
    input  wire [5:0]             base_qp,
    // Supply the QP for the current search. Its weight and validity reach the search one clock later.
    input  wire [5:0]             lambda_qp,
    input  wire                   lambda_qp_valid,
    // A P picture requires a valid reference at frame_start and at search launch.
    input  wire                   reference_valid,

    // Request the next raster position and take its slot number on src_valid.
    // Ignore src_valid during rst and frame_start.
    input  wire                   src_req,
    input  wire [MB_X_W-1:0]      src_mb_x,
    input  wire [MB_Y_W-1:0]      src_mb_y,
    input  wire [MB_IDX_W-1:0]    src_mb_idx,
    output wire                   src_valid,
    output wire [1:0] src_slot,
    // Read {source slot, word} with one clock of latency. Return the slot with src_release.
    input wire [8:0] src_rd_addr,
    output wire [31:0] src_rd_data,
    input wire src_release,
    input wire [1:0] src_release_slot,
    // Predictor slots have their own release, independent of the four source slots.
    input wire pred_release,
    input wire pred_release_slot,
    // The core signals its decision for the outstanding candidate.
    input wire p_decided,
    // Read predictor words 0..95 of the granted slot. The result follows the address by one clock.
    // The engine also addresses word 96 and ignores the result.
    output wire                   src_pred_slot,
    input  wire [7:0]             pred_rd_addr,
    output logic [31:0]           pred_rd_data,
    // High at P-picture grants outside the refresh band. The SAD excludes the vector cost.
    output wire                   src_candidate,
    output logic signed [15:0]    src_mv_l0_x_qpel,
    output logic signed [15:0]    src_mv_l0_y_qpel,
    output wire [5:0]             src_requested_qp,
    output logic [16:0]           src_p16_y_sad,

    // Each port responds one clock later, with two samples for luma and one for chroma.
    output wire                   ry_valid,
    output wire [YA-1:0]          ry_addr,
    input  wire [15:0]            ry_data,
    output wire                   rc_valid,
    output wire                   rc_is_cr,
    output wire [CA-1:0]          rc_addr,
    input  wire [7:0]             rc_data,

    // Reference reads use beat-aligned word addresses. Return 16 bytes with valid one clock later.
    output wire                   ref_rd_valid,
    output wire [REF_AW-1:0]      ref_rd_addr,
    input  wire                   ref_rd_data_valid,
    input  wire [127:0]           ref_rd_beat,

    // Pulses once per picture when two source macroblocks are in their slots and, in a P picture,
    // the first search result is there. Grants do not depend on it.
    output logic                  prime_done,
    // Report source order separately. The combined fault holds until reset or the next picture.
    output wire                   source_order_fault,
    output logic                  fault
);

    // A beat spans two chroma block widths. The fetch also requires at least three macroblock rows.
    if ((W_MBS % 2 != 0 || W_MBS < 4 || H_MBS < 3)) begin : g_subpel_size
        $fatal(1, "ref_mb_source_stream: invalid size %0d x %0d (need even width >= 4 and height >= 3)",
               W_MBS, H_MBS);
    end

    // ---- Source and predictor slots ----
    // The source stream tracks four slots. Index parity selects one of two predictor slots.
    wire       current_src_valid;
    wire       current_bundle_ready;
    wire       current_next_bundle_ready;
    wire       current_prime_done;
    wire [31:0] search_current_rd_data;

    wire       subpel_busy, subpel_done, subpel_fault, subpel_pred_fill_start;
    wire [1:0] subpel_current_rd_slot;
    wire [3:0] subpel_current_rd_row;
    wire [3:0] subpel_current_rd_first;
    wire signed [15:0] subpel_mv_x_qpel, subpel_mv_y_qpel;
    wire [16:0] subpel_p16_y_sad;
    wire signed [7:0] subpel_left_mv_x;
    wire signed [5:0] subpel_left_mv_y;

    logic      frame_is_p_q;
    logic [5:0] base_qp_q;
    logic [CTR_W-1:0] cur_idx_q;
    logic [MB_X_W-1:0] cur_mb_x_q;
    logic [MB_Y_W-1:0] cur_mb_y_q;
    wire cur_par = cur_idx_q[0];

    slice_rows #(.H_MBS(H_MBS)) u_rows (
        .clk, .rst, .frame_start, .frame_is_p, .frame_slice_rows, .frame_refresh_rows,
        .mb_y(cur_mb_y_q), .advance(current_src_valid && cur_mb_x_q == MB_X_W'(W_MBS - 1)),
        .flags(src_flags), .cycle_start, .recovery_count
    );

    // The result of a search and its predictor become ready together, for each slot.
    logic [1:0] decision_ready_q;
    logic signed [15:0] decision_mv_x_q [2];
    logic signed [15:0] decision_mv_y_q [2];
    logic [16:0] decision_p16_sad_q [2];

    typedef enum logic [1:0] {
        SL_FREE, SL_FILLING, SL_PUBLISHED, SL_LEASED
    } slot_state_t;
    slot_state_t slot_state_q [2];
    logic cand_q;

    wire grant_enable_c = !frame_is_p_q || decision_ready_q[cur_par];

    // The source may fill ahead while the current P-picture grant waits for its prediction.
    mb_source_stream #(.W_MBS(W_MBS), .H_MBS(H_MBS)) u_current_source (
        .clk(clk), .rst(rst), .frame_start(frame_start),
        .src_req(src_req), .src_mb_x(src_mb_x), .src_mb_y(src_mb_y),
        .src_mb_idx(src_mb_idx),
        .grant_enable(grant_enable_c),
        .src_valid(current_src_valid),
        .src_bundle_ready(current_bundle_ready),
        .next_bundle_ready(current_next_bundle_ready),
        .src_slot(src_slot), .src_rd_addr(src_rd_addr), .src_rd_data(src_rd_data),
        .src_release(src_release), .src_release_slot(src_release_slot),
        // The search copies luma from the current or next source slot.
        .current_rd_slot(subpel_current_rd_slot),
        .current_rd_row(subpel_current_rd_row),
        .current_rd_first(subpel_current_rd_first),
        .current_rd_data(search_current_rd_data),
        .ry_valid(ry_valid), .ry_addr(ry_addr), .ry_data(ry_data),
        .rc_valid(rc_valid), .rc_is_cr(rc_is_cr), .rc_addr(rc_addr),
        .rc_data(rc_data),
        .prime_done(current_prime_done),
        .req_order_violation_q(source_order_fault)
    );

    assign src_valid = current_src_valid;

    // ---- Grant data ----
    // Present the selected slot and its candidate until the grant advances the index.
    assign src_pred_slot = cur_par;
    assign src_candidate = frame_is_p_q && decision_ready_q[cur_par] && !src_flags.refresh;
    assign src_requested_qp = base_qp_q;
    always_comb begin
        src_mv_l0_x_qpel = 16'sd0;
        src_mv_l0_y_qpel = 16'sd0;
        src_p16_y_sad = '0;
        if (src_candidate) begin
            src_mv_l0_x_qpel = decision_mv_x_q[cur_par];
            src_mv_l0_y_qpel = decision_mv_y_q[cur_par];
            src_p16_y_sad = decision_p16_sad_q[cur_par];
        end
    end

    // ---- Search launch and cost ----
    // The query follows the current target while the search waits for source data.
    assign mv_query_mb_x = cur_mb_x_q;
    assign mv_query_has_top = !src_flags.slice_start;
    // A leased predictor slot delays only the final pass.
    wire search_start = frame_is_p_q && reference_valid &&
        current_bundle_ready && !decision_ready_q[cur_par] &&
        !subpel_busy && !subpel_done;

    // Map the search QP to the weight of each estimated motion vector bit.
    function automatic logic [6:0] p_decision_lambda(input logic [5:0] qp);
        unique case (qp)
            6'd16, 6'd17, 6'd18, 6'd19: p_decision_lambda = 7'd2;
            6'd20, 6'd21, 6'd22: p_decision_lambda = 7'd3;
            6'd23, 6'd24, 6'd25: p_decision_lambda = 7'd4;
            6'd26: p_decision_lambda = 7'd5;
            6'd27, 6'd28: p_decision_lambda = 7'd6;
            6'd29: p_decision_lambda = 7'd7;
            6'd30: p_decision_lambda = 7'd8;
            6'd31: p_decision_lambda = 7'd9;
            6'd32: p_decision_lambda = 7'd10;
            6'd33: p_decision_lambda = 7'd11;
            6'd34: p_decision_lambda = 7'd13;
            6'd35: p_decision_lambda = 7'd14;
            6'd36: p_decision_lambda = 7'd16;
            6'd37: p_decision_lambda = 7'd18;
            6'd38: p_decision_lambda = 7'd20;
            6'd39: p_decision_lambda = 7'd23;
            6'd40: p_decision_lambda = 7'd25;
            6'd41: p_decision_lambda = 7'd29;
            6'd42: p_decision_lambda = 7'd32;
            6'd43: p_decision_lambda = 7'd36;
            6'd44: p_decision_lambda = 7'd40;
            6'd45: p_decision_lambda = 7'd45;
            6'd46: p_decision_lambda = 7'd51;
            6'd47: p_decision_lambda = 7'd57;
            6'd48: p_decision_lambda = 7'd64;
            6'd49: p_decision_lambda = 7'd72;
            6'd50: p_decision_lambda = 7'd81;
            6'd51: p_decision_lambda = 7'd91;
            default: p_decision_lambda = 7'd1;  // QP 0..15 (52..63 invalid)
        endcase
    endfunction

    // Register the weight together with its validity.
    logic [6:0] mv_lambda_q;
    logic mv_lambda_valid_q;
    always_ff @(posedge clk) begin
        if (rst || frame_start) begin
            mv_lambda_q <= 7'd1;
            mv_lambda_valid_q <= 1'b0;
        end else begin
            mv_lambda_q <= p_decision_lambda(lambda_qp);
            mv_lambda_valid_q <= lambda_qp_valid;
        end
    end

    // ---- Motion search ----
    // The target stays at this raster position until a grant. Only pred_fill_start can
    // take its predictor slot out of the free state, so the offer holds through reservation.
    assign mv_query_left_mv_x = subpel_left_mv_x;
    assign mv_query_left_mv_y = subpel_left_mv_y;
    p16_subpel_search #(.W_MBS(W_MBS), .H_MBS(H_MBS)) u_subpel (
        .clk(clk), .rst(rst), .frame_start(frame_start),
        .start(search_start && !frame_start && !rst),
        .limit_mv(src_flags.limit_mv),
        .target_mb_x(cur_mb_x_q), .target_mb_y(cur_mb_y_q),
        .busy(subpel_busy), .done(subpel_done), .fault(subpel_fault),
        .next_bundle_ready(current_next_bundle_ready),
        .src_bundle_ready(current_bundle_ready),
        .src_slot(src_slot),
        .current_rd_slot(subpel_current_rd_slot),
        .current_rd_row(subpel_current_rd_row),
        .current_rd_first(subpel_current_rd_first),
        .current_rd_data(search_current_rd_data),
        .ref_rd_valid(ref_rd_valid), .ref_rd_addr(ref_rd_addr),
        .ref_rd_data_valid(ref_rd_data_valid), .ref_rd_beat(ref_rd_beat),
        .left_searched_mv_x(subpel_left_mv_x), .left_searched_mv_y(subpel_left_mv_y),
        .query_mvp_x(mv_query_mvp_x), .query_mvp_y(mv_query_mvp_y),
        .mv_lambda_valid(mv_lambda_valid_q), .mv_lambda(mv_lambda_q),
        .target_slot(cur_par),
        .slot_free(slot_state_q[cur_par] == SL_FREE),
        .pred_fill_start(subpel_pred_fill_start),
        .selected_mv_x_qpel(subpel_mv_x_qpel), .selected_mv_y_qpel(subpel_mv_y_qpel),
        .selected_p16_y_sad(subpel_p16_y_sad),
        .pred_rd_addr(pred_rd_addr), .pred_rd_data(pred_rd_data)
    );

    // ---- Decisions and predictor leases ----
    // One candidate can await a decision. A slot goes from free to filling, published and
    // leased. Only a release, a picture boundary or reset makes a leased slot free.
    wire cand_accept_c = current_src_valid && src_candidate;
    wire decided_c = p_decided && cand_q;
    always_ff @(posedge clk) begin
        if (rst) begin
            cand_q <= 1'b0;
            for (int par = 0; par < 2; par++) slot_state_q[par] <= SL_FREE;
        end else if (frame_start) begin
            cand_q <= 1'b0;
            for (int par = 0; par < 2; par++) slot_state_q[par] <= SL_FREE;
        end else begin
            if (cand_accept_c) begin
                cand_q <= 1'b1;
            end else if (decided_c)
                cand_q <= 1'b0;
            if (pred_release)
                slot_state_q[pred_release_slot] <= SL_FREE;
            if (subpel_pred_fill_start)
                slot_state_q[cur_par] <= SL_FILLING;
            if (subpel_done)
                slot_state_q[cur_par] <= SL_PUBLISHED;
            if (current_src_valid && frame_is_p_q)
                slot_state_q[cur_par] <= SL_LEASED;
        end
    end

`ifndef SYNTHESIS
    // Check the row plan independently of the grant counter and slice countdown.
    int check_begin, check_end;
    always_ff @(posedge clk) begin
        if (rst) begin
            check_begin <= 0;
            check_end <= 0;
        end else if (frame_start) begin
            int first;
            first = frame_is_p && frame_refresh_rows != 0 && check_end < H_MBS ? check_end : 0;
            check_begin <= first;
            check_end <= frame_is_p ? first + int'(frame_refresh_rows) : 0;
        end else if (current_src_valid || search_start) begin
            int y, period;
            slice_rows_pkg::row_flags_t expected;
            y = int'(cur_mb_y_q);
            period = frame_slice_rows == 0 ? H_MBS : int'(frame_slice_rows);
            expected.unfiltered_top = y == check_end && y != 0;
            expected.unfiltered_next = y + 1 == check_end && y + 1 < H_MBS;
            expected.slice_start = y % period == 0 || expected.unfiltered_top;
            expected.slice_end = (y + 1) % period == 0 || expected.unfiltered_next || y + 1 == H_MBS;
            expected.limit_mv = y + 1 == check_begin;
            expected.refresh = y >= check_begin && y < check_end;
            if (current_src_valid && (src_mb_y !== cur_mb_y_q || src_flags !== expected))
                $fatal(1, "ref_mb_source_stream: row %0d flags %b, expected %b", y, src_flags, expected);
            if (search_start && (mv_query_has_top !== !expected.slice_start ||
                                src_flags.limit_mv !== expected.limit_mv))
                $fatal(1, "ref_mb_source_stream: search flags disagree with row %0d", y);
        end
    end

    // Check candidate ordering and the slot state at each transfer.
    always_ff @(posedge clk)
        if (!rst && !frame_start) begin
            if (p_decided && !cand_q)
                $fatal(1, "ref_mb_source_stream: decision without an outstanding candidate");
            if (p_decided && current_src_valid)
                $fatal(1, "ref_mb_source_stream: decision in the clock of a source accept");
            if (cand_accept_c && cand_q)
                $fatal(1, "ref_mb_source_stream: candidate accepted with a decision pending");
            if (subpel_pred_fill_start && slot_state_q[cur_par] != SL_FREE)
                $fatal(1, "ref_mb_source_stream: predictor written into a slot that is not free");
            if (subpel_done && slot_state_q[cur_par] != SL_FILLING)
                $fatal(1, "ref_mb_source_stream: result without a predictor fill in progress");
            if (current_src_valid && frame_is_p_q && slot_state_q[cur_par] != SL_PUBLISHED)
                $fatal(1, "ref_mb_source_stream: macroblock granted without its predictor");
            if (pred_release && frame_is_p_q && slot_state_q[pred_release_slot] != SL_LEASED)
                $fatal(1, "ref_mb_source_stream: release of a predictor slot that is not in use");
        end
`endif

    // ---- Picture progress ----
    // Remember source priming until the first P-picture result is ready. Report it once per picture.
    logic current_prime_seen_q;
    logic prime_reported_q;

    always_ff @(posedge clk) begin
        if (rst) begin
            frame_is_p_q <= 1'b0;
            base_qp_q <= 6'd30;
            cur_idx_q <= '0;
            cur_mb_x_q <= '0;
            cur_mb_y_q <= '0;
            decision_ready_q <= 2'b00;
            for (int par = 0; par < 2; par++) begin
                decision_mv_x_q[par] <= 16'sd0;
                decision_mv_y_q[par] <= 16'sd0;
                decision_p16_sad_q[par] <= 17'd0;
            end
            current_prime_seen_q <= 1'b0;
            prime_reported_q <= 1'b0;
            prime_done <= 1'b0;
            fault <= 1'b0;
        end else begin
            prime_done <= 1'b0;

            if (frame_start) begin
                frame_is_p_q <= frame_is_p;
                base_qp_q <= base_qp;
                cur_idx_q <= '0;
                cur_mb_x_q <= '0;
                cur_mb_y_q <= '0;
                decision_ready_q <= 2'b00;
                for (int par = 0; par < 2; par++) begin
                    decision_mv_x_q[par] <= 16'sd0;
                    decision_mv_y_q[par] <= 16'sd0;
                    decision_p16_sad_q[par] <= 17'd0;
                end
                current_prime_seen_q <= 1'b0;
                prime_reported_q <= 1'b0;
                fault <= frame_is_p && !reference_valid;
            end else begin
                if (source_order_fault)
                    fault <= 1'b1;

                if (current_prime_done)
                    current_prime_seen_q <= 1'b1;

                if (!prime_reported_q) begin
                    if ((!frame_is_p_q && current_prime_done) ||
                        (frame_is_p_q &&
                         (current_prime_seen_q || current_prime_done) &&
                         decision_ready_q[0])) begin
                        prime_done <= 1'b1;
                        prime_reported_q <= 1'b1;
                    end
                end

                // Publish candidate metadata and the completed prediction together.
                if (subpel_done) begin
                    decision_mv_x_q[cur_par] <= subpel_mv_x_qpel;
                    decision_mv_y_q[cur_par] <= subpel_mv_y_qpel;
                    decision_ready_q[cur_par] <= 1'b1;
                    decision_p16_sad_q[cur_par] <= subpel_p16_y_sad;
                end
                if (subpel_fault)
                    fault <= 1'b1;

                // A grant consumes the ready flag. Slot releases follow independently.
                if (current_src_valid) begin
                    decision_ready_q[cur_par] <= 1'b0;
                    cur_idx_q <= cur_idx_q + 1'b1;
                    if (cur_mb_x_q == MB_X_W'(W_MBS - 1)) begin
                        cur_mb_x_q <= '0;
                        cur_mb_y_q <= cur_mb_y_q + 1'b1;
                    end else begin
                        cur_mb_x_q <= cur_mb_x_q + 1'b1;
                    end
                end
            end
        end
    end
endmodule

`default_nettype wire
