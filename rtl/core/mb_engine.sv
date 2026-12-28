// Copyright 2026 Mark Gajevskis
// SPDX-License-Identifier: Apache-2.0

// This engine chooses how to code each macroblock and reconstructs its samples for deblocking.
//
// Pulse frame_start with the slice QP and hold frame_is_p and frame_drop for the picture.
// The mode decision stage requests macroblocks in raster order. Present src_flags one clock before acceptance and
// through the grant. The first row of each slice has no top prediction or coding neighbours.
// Supply the QP, slot numbers and motion data together on src_req && src_valid.
// Both memories return four samples one clock after the address, first sample in bits 7:0.
// Keep each granted slot intact until its own release pulse.
//
// The mode decision stage reads the row above in 22 steps of two clocks. Then it takes 48 load beats for I16
// and chroma and 76 for the I4x4 preview. It compares the sum of all 16 preview SADs with the
// best I16 SAD, including mode penalties. A candidate takes one more clock to compare the winning
// intra cost with P16x16.
//
// When idle, the reconstruction stage accepts a mode decision as soon as the deblocking filter permits it.
// The decision stage can then work on the next macroblock. Reconstruction has priority on the source port
// and rebuilds I4x4 predictions from reconstructed neighbours. Supply four rows in the four clocks after each
// residual block request. With frame_drop, the reconstruction stage removes sparse unit levels from P16x16
// luma before reconstruction and coding. A P16x16 macroblock becomes a skip when no level
// is left and its vector equals the inferred skip vector.
//
// Each macroblock produces 96 rows of four samples. Assert recon_ready when reconstruction accepts an I4x4
// decision or when chroma DC processing ends for I16 and P16x16. Keep it high through the last row.
// Ten clocks of context writes precede recon_mb_done. Reconstruction can then wait for the coder
// without delaying deblocking. Sample the coding fields on the one-clock handoff pulse. Release
// the level bank before asserting handoff_ready for another macroblock, including after a skip.

module mb_engine #(
    parameter int W_MBS = 80,
    parameter int H_MBS = 45,
    localparam int MB_X_W  = ($clog2(W_MBS) > 1) ? $clog2(W_MBS) : 1,
    localparam int MB_Y_W  = ($clog2(H_MBS) > 1) ? $clog2(H_MBS) : 1,
    localparam int MB_IDX_W = ($clog2(W_MBS*H_MBS) > 1) ?
                              $clog2(W_MBS*H_MBS) : 1
) (
    // Query the motion vector predictor for the next source position. The answer takes one clock.
    // The left neighbour counts with its searched vector, in quarter samples, because its
    // coding decision can still be open.
    input wire [MB_X_W-1:0] mv_query_mb_x,
    input wire mv_query_has_top,
    input wire signed [7:0] mv_query_left_mv_x,
    input wire signed [5:0] mv_query_left_mv_y,
    output logic signed [15:0] mv_query_mvp_x, mv_query_mvp_y,

    // Synchronous reset and picture controls. frame_qp supplies the previous QP for macroblock zero.
    input  logic                  clk,
    input  logic                  rst,
    input  logic                  frame_start,
    input  logic                  frame_is_p,
    input  logic                  frame_drop,
    input  logic [5:0]            frame_qp,
    // requested_qp, 0..51, sets the cost weights and the quantiser of the next macroblock. Below 10
    // a level can be too large for its CAVLC code.
    input  logic [5:0]            requested_qp,

    // The front holds the requested position until src_valid. Source words are in raster order.
    output logic                  src_req,
    output logic [MB_X_W-1:0]     src_mb_x,
    output logic [MB_Y_W-1:0]     src_mb_y,
    output logic [MB_IDX_W-1:0]   src_mb_idx,
    input  logic                  src_valid,
    input wire [1:0] src_slot,
    output wire [8:0] src_rd_addr,
    input wire [31:0] src_rd_data,
    output wire src_release,
    output wire [1:0] src_release_slot,
    // Both read addresses select a slot above a seven-bit word index. Predictors use four
    // words per block in Y, Cb, Cr order, words 0..95. The data of word 96 are not used.
    input  wire                   src_pred_slot,
    output wire [7:0]             pred_rd_addr,
    input  wire [31:0]            pred_rd_data,
    // High with a candidate for P16x16, low for an intra macroblock. Must be low in I pictures.
    // The vector is in quarter samples, within +/-67 horizontally and +/-19 vertically. In a P
    // picture every macroblock comes with a predictor slot, also one without a candidate.
    input  slice_rows_pkg::row_flags_t src_flags,
    input  logic                  src_candidate,
    input  logic signed [15:0]    src_mv_l0_x_qpel,
    input  logic signed [15:0]    src_mv_l0_y_qpel,
    // Luma SAD of the candidate.
    input  logic [16:0]           src_p16_y_sad,
    // Pulses when the front stores a candidate's decision in the motion context.
    output logic                  p_decided,

    // Tail position and intra modes. The front may already be requesting the next macroblock.
    output logic [MB_IDX_W-1:0]   mb_idx,
    output logic [MB_X_W-1:0]     mb_x,
    output logic [MB_Y_W-1:0]     mb_y,
    output logic [1:0]            i16_mode_q,
    output logic [1:0]            chroma_mode_q,

    // The tail registers handoff once the coder is ready and the source slot can be released.
    output logic                  handoff,
    input  logic                  handoff_ready,
    // Blocks the adoption of a decision.
    input  logic                  recon_admit_hold,
    // Return the predictor slot after replay or once the front selects intra in a P picture.
    output logic                  pred_release,
    output logic                  pred_release_slot,

    // Level indices 0..399 select one signed coefficient with one clock of latency.
    // The error flag reports a level read or write of the tail on a handoff, or a second handoff
    // before the release. A release clears it.
    input  logic                  qlevel_release,
    input  logic [8:0]            qlevel_b_index,
    output logic signed [15:0]    qlevel_b_rdata,
    output logic                  qlevel_ownership_violation_q,
    // Coded block pattern (CBP) and 27 five-bit counts of non-zero levels, block zero low.
    output logic                  cbp_luma_ac,
    output logic [1:0]            cbp_chroma,
    output logic [27*5-1:0]       tc_per_block,

    // Final class and motion vector difference. For I4x4, each mode occupies four bits
    // in the block order of the standard, starting at bit zero.
    output logic                  mb_is_inxn,
    output logic                  mb_is_skip,
    output logic                  mb_is_p16,
    output logic signed [15:0]    mvd_l0_x,
    output logic signed [15:0]    mvd_l0_y,
    output logic [16*4-1:0]       inxn_chosen_spec,
    output logic [16*4-1:0]       inxn_pred_spec,
    output logic [3:0]            cbp_luma_4bits,

    // The row flags that came with the grant.
    output slice_rows_pkg::row_flags_t mb_flags,
    // Signed QP change modulo 52, zero when the bit stream omits this field.
    output logic signed [6:0]     mb_qp_delta,

    // Counts for the blocks above, low to high, four Y, two Cb and two Cr. Zero in the first row.
    output logic [8*5-1:0]        top_tc_snapshot,

    // Place rows by tag (0..15 Y, 16..19 Cb, 20..23 Cr) and row within the block.
    // I4x4 luma follows visit order. The first sample occupies bits 31:24.
    output logic                  recon_valid,
    input  logic                  recon_ready,
    output logic [31:0]           recon_pixels,
    output logic [4:0]            recon_tag,
    output logic [1:0]            recon_row,
    // Sample the position, effective QP, class (intra or inter), vector and raster luma mask
    // on recon_mb_done.
    output logic                  recon_mb_done,
    output logic [MB_X_W-1:0]     recon_mb_x,
    output logic [MB_Y_W-1:0]     recon_mb_y,
    output logic [5:0]            recon_effective_qpy,
    output logic                  recon_inter,
    output logic signed [15:0]    recon_mv_l0_x,
    output logic signed [15:0]    recon_mv_l0_y,
    output logic [15:0]           recon_luma_nz_4x4
);
    logic mb_decided;

    import block_mapping_pkg::*;

    localparam int EDGE_AW = ($clog2(4 * W_MBS) > 1) ?
                             $clog2(4 * W_MBS) : 1;
    localparam int NCM_AW  = ($clog2(10 * W_MBS) > 1) ?
                             $clog2(10 * W_MBS) : 1;

    // ---- Front and tail control ----
    // The load counts include edge words. Only reads of source samples contend with the tail.
    localparam int MB_LOAD_BEATS      = 48;
    localparam int PREVIEW_LOAD_BEATS = 76;
    localparam int EDGE_STEPS       = 22;

    // The tail writes counts and modes before handing the macroblock to the coder.
    typedef enum logic [2:0] {
        ST_IDLE,
        ST_RECON_NCM_WRITE,
        ST_COMMIT_HANDOFF,
        ST_FRAME_DONE,
        ST_ROW_STREAM
    } state_t;

    state_t state_q;

    // The front holds its result in F_DECIDED until adoption.
    typedef enum logic [3:0] {
        F_IDLE,
        F_SRC_WAIT,
        F_EDGE_ISSUE,
        F_EDGE_CAPTURE,
        F_LOAD_MB,
        F_MB_START_0,
        F_MB_START_1,
        F_PREVIEW_LOAD,
        F_BLOCK_START,
        F_BLOCK_WAIT,
        F_MB_WAIT,
        F_DECIDED,
        F_FRAME_DONE,
        F_COST
    } fstate_t;

    fstate_t f_state_q;

    // ---- Tail context ----
    // Keep the adopted class for reconstruction even if the final CBP allows skip coding.
    logic [MB_X_W-1:0]  cur_mb_x_q;
    logic [MB_Y_W-1:0]  cur_mb_y_q;
    logic [MB_IDX_W-1:0] cur_mb_idx_q;
    logic [5:0] requested_qp_q;
    // A match with the inferred skip vector is known before the residual is available.
    logic       mb_mv_is_skip_q;
    logic       mb_conv_skip_q;
    logic [5:0] qpy_prev_q;          // Last QP available to the decoder.
    logic signed [6:0] mb_qp_delta_q;
    logic       mb_is_p16_q;
    logic signed [15:0] mb_mv_l0_x_q, mb_mv_l0_y_q;
    logic signed [15:0] mb_mvd_l0_x_q, mb_mvd_l0_y_q;

    // ---- Front context ----
    // The tail copies these fields together on adoption.
    logic [MB_X_W-1:0]  f_mb_x_q;
    logic [MB_Y_W-1:0]  f_mb_y_q;
    logic [MB_IDX_W-1:0] f_mb_idx_q;
    logic [5:0] f_requested_qp_q;
    logic       f_mv_is_skip_q;
    logic       f_is_p16_q;
    logic signed [15:0] f_mv_x_q, f_mv_y_q, f_mvd_x_q, f_mvd_y_q;
    logic [1:0] f_slot_q;
    logic       f_pred_slot_q;
    slice_rows_pkg::row_flags_t f_flags_q;
    logic       f_top_av_q, f_top_right_av_q, f_left_av_q;
    logic [7:0] f_corner_y_q;
    logic [7:0] f_ncm_top_byte_q [2];
    logic [8*5-1:0] f_top_tc_q;
    logic [3:0] f_i4_mode_q [16];
    logic [1:0] f_i16_mode_q, f_chroma_mode_q;
    logic       f_is_inxn_q;
    logic       f_tag_q;             // Alternates at each adoption.
    logic       f_pred_release_pending_q;
    // A candidate follows the intra path until F_COST. Equal costs favour P16x16.
    logic       f_is_cand_q;
    logic [16:0] f_p16_sad_q;
    logic [16:0] f_inter_cost_q;
    logic [17:0] f_intra_cost_q;
    wire        f_cost_intra_c = f_intra_cost_q < {1'b0, f_inter_cost_q};
    wire        adopt_c;
    wire        front_decided_c = (f_state_q == F_DECIDED);

    // ---- Source slot release ----
    // The tail releases its source slot when the reconstruction is complete.
    logic [1:0] source_slot_q;
    logic source_live_q;
    assign src_release = source_live_q && (state_q == ST_COMMIT_HANDOFF);
    assign src_release_slot = source_slot_q;
    always_ff @(posedge clk) begin
        if (rst || frame_start) begin
            source_slot_q <= 2'd0;
            source_live_q <= 1'b0;
        end else begin
            if (src_release) source_live_q <= 1'b0;
            if (adopt_c) begin
                source_slot_q <= f_slot_q;
                source_live_q <= 1'b1;
            end
        end
    end

    // ---- Source loads ----
    // Edge words are local. Source words advance the load only on a registered grant.
    logic       src_front_grant_q;
    logic [5:0] mb_load_idx_q;
    logic [6:0] preview_load_idx_q;
    wire        f_load_fire_c = (f_state_q == F_LOAD_MB) &&
        ((mb_load_idx_q < 6'd16) || src_front_grant_q);
    wire        f_prev_fire_c = (f_state_q == F_PREVIEW_LOAD) &&
        ((preview_load_idx_q < 7'd4) || (preview_load_idx_q >= 7'd68) ||
         src_front_grant_q);
    wire        source_accept_c;
    wire        source_cand_c;

    // ---- Reconstructed neighbours ----
    // Separate top rows let the front refill its registers while the tail predicts.
    logic [7:0] f_top_y_q       [16];
    logic [7:0] f_top_right_y_q [4];
    logic [7:0] f_top_cb_q      [8];
    logic [7:0] f_top_cr_q      [8];
    logic [7:0] t_top_y_q       [16];
    logic [7:0] t_top_right_y_q [4];
    logic [7:0] t_top_cb_q      [8];
    logic [7:0] t_top_cr_q      [8];
    // At adoption, the preceding tail's right column becomes the reconstructed left edge.
    logic [7:0] left_y_q      [16];
    logic [7:0] left_cb_q     [8];
    logic [7:0] left_cr_q     [8];
    logic [7:0] next_left_y_q  [16];
    logic [7:0] next_left_cb_q [8];
    logic [7:0] next_left_cr_q [8];
    logic [7:0] corner_y_q;
    logic       top_av_q;
    logic       top_right_av_q;
    logic       left_av_q;
    logic [127:0] t_top_flat, t_left_flat;
    logic [31:0] t_top_right_flat;
    always_comb begin
        for (int k = 0; k < 16; k++) begin
            t_top_flat[k*8 +: 8] = t_top_y_q[k];
            t_left_flat[k*8 +: 8] = left_y_q[k];
        end
        for (int k = 0; k < 4; k++) t_top_right_flat[k*8 +: 8] = t_top_right_y_q[k];
    end

    logic [4:0] edge_step_q;
    logic [3:0] block_idx_q;
    // Time since the tail's last accepted I4x4 request limits when a preview can start.
    logic [5:0] tail_blk_age_q;

    // Row memory has separate ports for luma, chroma and the count and mode bytes (ncm).
    logic               row_edge_y_we;
    logic [EDGE_AW-1:0] row_edge_y_waddr;
    logic [31:0]        row_edge_y_wdata;
    logic [EDGE_AW-1:0] row_edge_y_raddr;
    logic [31:0]        row_edge_y_rdata;
    logic               row_edge_c_we;
    logic [EDGE_AW-1:0] row_edge_c_waddr;
    logic [31:0]        row_edge_c_wdata;
    logic [EDGE_AW-1:0] row_edge_c_raddr;
    logic [31:0]        row_edge_c_rdata;
    logic               row_ncm_we;
    logic [NCM_AW-1:0]  row_ncm_waddr;
    logic [7:0]         row_ncm_wdata;
    logic [NCM_AW-1:0]  row_ncm_raddr;
    logic [7:0]         row_ncm_rdata;

    // ---- Intra evaluation ----
    // The front loads samples and requests one preview per block. The tail reuses the chosen modes.
    logic eval_load_we;
    logic [3:0] eval_load_bank;
    logic [5:0] eval_load_addr;
    logic [31:0] eval_load_data;
    logic eval_start;
    logic [3:0] eval_blk;
    logic eval_preview_mode;
    logic eval_top_av;
    logic eval_top_right_av;
    logic eval_left_av;
    logic eval_corner_av;
    logic [7:0] eval_corner_px;
    logic eval_mb_eval_start;
    logic eval_i16_top_av;
    logic eval_i16_left_av;
    logic eval_done;
    logic [3:0] eval_done_blk;
    logic [3:0] eval_best_mode_q;
    logic eval_mb_eval_done;
    logic [1:0] eval_i16_best_q;
    logic [16:0] eval_i16_best_sad;
    wire [16:0] i16_winner_sad = eval_i16_best_sad;
    logic [1:0] eval_chroma_best_q;
    logic [16:0] eval_inxn_preview_sum_q;

    // A plain intra macroblock chooses I4x4 only if its summed SAD beats I16 by more than
    // 1024. For a candidate each mode pays an estimate of its header bits, times lambda.
    // All three numbers come from experiments, not from the standard. Ties favour I16.
    localparam logic [17:0] I16_HEADER_BITS = 18'd20, I4_HEADER_BITS = 18'd88;
    logic pick_inxn_c;
    logic mb_decision_c;
    // A luma SAD can reach 256 * 255. Widen before including the mode cost.
    (* use_dsp = "no" *) logic [17:0] f_k16_q;
    (* use_dsp = "no" *) logic [17:0] f_k4_q;
    logic [17:0] c16_c, c4_c;
    logic        pick_charged_c;
    always_comb begin
        pick_inxn_c = ({1'b0, eval_inxn_preview_sum_q} + 18'd1024) <
                      {1'b0, i16_winner_sad};
        c16_c = {1'b0, i16_winner_sad} + f_k16_q;
        c4_c = {1'b0, eval_inxn_preview_sum_q} + f_k4_q;
        pick_charged_c = c4_c < c16_c;
        mb_decision_c = (f_is_cand_q ? pick_charged_c : pick_inxn_c);
    end

    // ---- Candidate cost ----
    // Weight the estimated bit count by lambda at the requested QP. The inter estimate counts
    // the signed Exp-Golomb bits for both components of the motion vector difference (MVD).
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
            default: p_decision_lambda = 7'd1;  // QP 0..15.
        endcase
    endfunction

    // The code length is twice the highest set bit index of codeNum + 1, plus one.
    // Differences up to 134 horizontally and 38 vertically fit in 9 and 7 signed bits.
    function automatic logic [4:0] len_se9(input logic signed [8:0] v);
        logic signed [10:0] twice;
        logic [9:0] k1;
        logic [3:0] msb;
        begin
            twice = {{2{v[8]}}, v} <<< 1;
            k1 = (v > 9'sd0) ? twice[9:0] : 10'(11'sd1 - twice);
            msb = 4'd0;
            for (int b = 1; b < 10; b++)
                if (k1[b]) msb = 4'(b);
            len_se9 = {msb, 1'b1};
        end
    endfunction

    function automatic logic [3:0] len_se7(input logic signed [6:0] v);
        logic signed [8:0] twice;
        logic [7:0] k1;
        logic [2:0] msb;
        begin
            twice = {{2{v[6]}}, v} <<< 1;
            k1 = (v > 7'sd0) ? twice[7:0] : 8'(9'sd1 - twice);
            msb = 3'd0;
            for (int b = 1; b < 8; b++)
                if (k1[b]) msb = 3'(b);
            len_se7 = {msb, 1'b1};
        end
    endfunction

    // While the front evaluates intra modes, register lambda and the bit count, then their
    // product, then the sum with the search SAD. Both costs use the weight for the QP that
    // came with the macroblock.
    wire [6:0] cost_lambda_c = p_decision_lambda(f_requested_qp_q);
    wire [5:0] cost_mvd_bits_c = 6'(len_se9(f_mvd_x_q[8:0])) +
                                 6'(len_se7(f_mvd_y_q[6:0]));
    logic [6:0] f_cost_lambda_q;
    logic [5:0] f_cost_bits_q;
    (* use_dsp = "no" *) logic [12:0] f_cost_term_q;
    (* use_dsp = "no" *) wire [12:0] cost_mv_term_c =
        {6'd0, f_cost_lambda_q} * {7'd0, f_cost_bits_q};
    wire [17:0] cost_inter_c = {1'b0, f_p16_sad_q} + {5'd0, f_cost_term_q};
    always_ff @(posedge clk) begin
        if (rst || frame_start) begin
            f_cost_lambda_q <= 7'd0;
            f_cost_bits_q <= 6'd0;
            f_cost_term_q <= 13'd0;
            f_inter_cost_q <= 17'd0;
            f_k16_q <= 18'd0;
            f_k4_q <= 18'd0;
        end else begin
            f_cost_lambda_q <= cost_lambda_c;
            f_cost_bits_q <= cost_mvd_bits_c;
            f_cost_term_q <= cost_mv_term_c;
            f_inter_cost_q <= cost_inter_c[16:0];
            f_k16_q <= {11'd0, f_cost_lambda_q} * I16_HEADER_BITS;
            f_k4_q <= {11'd0, f_cost_lambda_q} * I4_HEADER_BITS;
        end
    end
    assign p_decided = (f_state_q == F_COST);

    // ---- I4x4 reconstruction ----
    // The tail asks the evaluator for prediction samples using a single chosen mode.
    logic eval_regen_start;
    logic eval_regen_accepted;
    logic eval_start_accepted;
    logic eval_scratch_we;
    logic [5:0] eval_scratch_addr;
    logic [31:0] eval_scratch_data;
    logic [3:0] eval_regen_mode;
    logic eval_regen_valid;
    logic [7:0] eval_regen_px [4];

    logic [3:0] i4_chosen_mode_q [16];
    logic [3:0] i4_cur_blk;

    // The tail records the most probable mode at each accepted prediction request.
    // Across macroblock boundaries the left modes come from registers and the top modes
    // from two packed bytes. A nibble of 0xF marks a neighbour without an I4x4 mode.
    logic [3:0] i4_pred_mode_q [16];
    logic [3:0] left_modes_q [4];
    logic [7:0] ncm_top_byte_q [2];
    logic [8*5-1:0] top_tc_snapshot_q;
    logic       mb_is_inxn_q;
    logic [3:0] i4_pred_c;

    // Intra prediction and inter replay share the input to the residual path.
    logic pred_start;
    logic pred_ready;
    logic pred_valid;
    logic [1:0] pred_plane;
    logic [7:0] pred_px [4];
    logic intra_pred_valid, inter_pred_valid;
    logic [1:0] intra_pred_plane, inter_pred_plane;
    logic [7:0] intra_pred_px [4];
    logic [7:0] inter_pred_px [4];
    logic inter_pred_done;
    logic pred_slot_q;
    always_ff @(posedge clk) begin
        if (rst || frame_start)
            pred_slot_q <= 1'b0;
        else if (adopt_c)
            pred_slot_q <= f_pred_slot_q;
    end

    // The tail counts non-zero levels as they leave the quantiser, four at a time.
    logic [4:0] tc_q [27];
    logic [3:0] recon_ncm_field_q;
    logic q_out_valid;
    logic signed [17:0] q_dout [4];

    logic ql_a_we;
    logic [3:0] ql_a_lane_we;
    logic [6:0] ql_a_row [4];
    logic signed [15:0] ql_a_wdata [4];
    logic signed [15:0] ql_a_rdata [4];
    logic ql_a_rd;

    logic [2:0] quant_tc_inc;
    logic [4:0] quant_tc_index;
    logic       handoff_fire;

    // Block row and column select both the stored edges and the I4x4 reconstruction memory.
    logic [1:0]          recon_bi;
    logic [1:0]          recon_bj;
    logic [1:0]          recon_row_idx;
    logic                recon_row_fire;

    // ---- Source acceptance and motion prediction ----
    assign source_cand_c = frame_is_p && src_candidate;
    assign src_req = (f_state_q == F_SRC_WAIT);
    assign source_accept_c = src_req && src_valid;

    logic signed [15:0] mvctx_skip_x, mvctx_skip_y;
    logic signed [15:0] mvctx_effective_x, mvctx_effective_y;
    logic signed [15:0] mvctx_mvd_x, mvctx_mvd_y;

    wire signed [15:0] query_mvp_x_c, query_mvp_y_c;
    // Register the answer every clock. The query tracks the position after the last acceptance.
    always_ff @(posedge clk) begin
        if (rst || frame_start) begin
            mv_query_mvp_x <= '0;
            mv_query_mvp_y <= '0;
        end else begin
            mv_query_mvp_x <= query_mvp_x_c;
            mv_query_mvp_y <= query_mvp_y_c;
        end
    end

    // An intra macroblock updates the motion context on acceptance. For a candidate, take the
    // vector difference then but delay the write until the front chooses intra or P16x16.
    wire ctx_store_c = (source_accept_c && !source_cand_c) || p_decided;
    wire ctx_inter_c = p_decided && !f_cost_intra_c;
    mv_context_pipe #(.W_MBS(W_MBS)) u_mv_context (
        .query_mb_x(mv_query_mb_x),
        .query_has_top(mv_query_has_top),
        .query_left_mv_x(mv_query_left_mv_x),
        .query_left_mv_y(mv_query_left_mv_y),
        .query_mvp_x(query_mvp_x_c), .query_mvp_y(query_mvp_y_c),
        .clk(clk),
        .rst(rst),
        .frame_start(frame_start),
        .src_accept(source_accept_c),
        .src_candidate(source_cand_c),
        .src_mv_x(src_mv_l0_x_qpel),
        .src_mv_y(src_mv_l0_y_qpel),
        .accept(ctx_store_c),
        .mb_x(f_mb_x_q),
        .mb_has_top(!src_flags.slice_start),
        .inter(ctx_inter_c),
        .inter_mv_x(f_mv_x_q),
        .inter_mv_y(f_mv_y_q),
        .skip_mv_x(mvctx_skip_x),
        .skip_mv_y(mvctx_skip_y),
        .effective_mv_x(mvctx_effective_x),
        .effective_mv_y(mvctx_effective_y),
        .mvd_x(mvctx_mvd_x),
        .mvd_y(mvctx_mvd_y)
    );

    assign src_mb_x = f_mb_x_q;
    assign src_mb_y = f_mb_y_q;
    assign src_mb_idx = f_mb_idx_q;

    // ---- Tail schedule ----
    // Switch level banks on the ready edge in the commit state. The handoff pulse is registered.
    assign handoff_fire = (state_q == ST_COMMIT_HANDOFF) && handoff_ready && !frame_start;
    wire rs_i16 = !mb_is_p16_q && !mb_is_inxn_q;
    wire rs_i4 = mb_is_inxn_q;
    wire rs_owner = (state_q != ST_IDLE) && (state_q != ST_FRAME_DONE);
    wire rs_run = (state_q == ST_ROW_STREAM);
    // Count from the first row-stream clock as zero. Launch I16 prediction at 1 and start
    // the residual controller at 61. It requests block zero at 62 for the first row at 63.
    wire rs_i16_launch, rs_i16_start;
    logic [5:0] age_q;
    always_ff @(posedge clk) begin
        if (rst || frame_start || !rs_run || !rs_i16)
            age_q <= 6'd0;
        else if (age_q != 6'd62)
            age_q <= age_q + 6'd1;
    end
    assign rs_i16_launch = age_q == 6'd1;
    assign rs_i16_start = age_q == 6'd61;

    wire rs_start = rs_run && (rs_i16 ? rs_i16_start : mb_decided);
    wire rs_q_valid, rs_q_iq, rs_q_dc, rs_q_intra;
    wire [5:0] rs_qp;
    wire [1:0] rs_dciq, rs_cls [4];
    wire signed [17:0] rs_din [4];
    wire rs_we, rs_rd, rs_level;
    wire [3:0] rs_lane_we;
    wire [6:0] rs_row [4];
    wire signed [15:0] rs_wdata [4];
    wire [2:0] rs_kind;
    wire [4:0] rs_level_blk;

    wire rs_req, rs_claim, rs_ready, rs_last_q;
    wire [4:0] rs_blk;
    wire rs_i4_req;
    wire rs_i4_luma = rs_run && rs_i4 && !rs_blk[4];
    assign i4_cur_blk = rs_blk[3:0];
    wire rs_row_valid = rs_i4_luma ? eval_regen_valid : pred_valid;
    wire rs_take = rs_ready && rs_row_valid;
    wire rs_pred_start = rs_i4 ? rs_start :
                         rs_i16 ? rs_i16_launch : rs_req && (rs_blk == 5'd0);
    // I4x4 takes luma from the evaluator. Drain the intra predictor's luma in parallel,
    // then hold its first Cb row until the residual controller requests chroma.
    wire rs_pred_ready = rs_i4_luma ? intra_pred_valid && (intra_pred_plane == 2'd0)
                                    : rs_ready;
    always_comb begin
        pred_valid = mb_is_p16_q ? inter_pred_valid : intra_pred_valid;
        pred_plane = mb_is_p16_q ? inter_pred_plane : intra_pred_plane;
        for (int lane = 0; lane < 4; lane++)
            pred_px[lane] = mb_is_p16_q
                ? inter_pred_px[lane] : intra_pred_px[lane];
    end
    assign pred_start = rs_owner && rs_pred_start;
    assign pred_ready = rs_owner ? rs_pred_ready :
                        (mb_is_inxn_q && pred_valid && (pred_plane == 2'd0));

    // ---- Entropy and deblocking outputs ----
    // Only the entropy coder sees a P16x16 converted to skip. The deblocking filter gets
    // the reconstructed P16x16 class, the same vector and the preceding QP.
    assign mb_is_inxn = mb_is_inxn_q;
    assign mb_is_skip = mb_conv_skip_q;
    assign mb_is_p16 = mb_is_p16_q && !mb_conv_skip_q;
    assign mvd_l0_x = mb_mvd_l0_x_q;
    assign mvd_l0_y = mb_mvd_l0_y_q;
    assign mb_qp_delta     = mb_qp_delta_q;
    assign top_tc_snapshot = top_tc_snapshot_q;
    wire rs_recon_valid;
    wire [4:0] rs_recon_blk;
    wire [1:0] rs_recon_row;
    wire [31:0] rs_pixels;
    // Reverse the residual path's byte order to put the first sample in the high byte.
    assign recon_valid = rs_owner && rs_recon_valid && !rst && !frame_start;
    assign recon_pixels = recon_to_row_word(rs_pixels);
    assign recon_tag = rs_recon_blk;
    assign recon_row = rs_recon_row;
    assign recon_mb_x = cur_mb_x_q;
    assign recon_mb_y = cur_mb_y_q;
    // I16 always signals a QP delta. I4x4 and P16x16 need a non-zero CBP to signal one.
    assign recon_effective_qpy = ((!mb_is_inxn_q && !mb_is_p16_q) ||
                                  (cbp_luma_4bits != 4'd0) ||
                                  (cbp_chroma != 2'd0)) ? requested_qp_q : qpy_prev_q;
    assign recon_inter = mb_is_p16_q;
    assign recon_mv_l0_x = mb_mv_l0_x_q;
    assign recon_mv_l0_y = mb_mv_l0_y_q;
    always_comb begin
        for (int k = 0; k < 16; k++) begin
            inxn_chosen_spec[k*4 +: 4] = i4_chosen_mode_q[k];
            inxn_pred_spec[k*4 +: 4] = i4_pred_mode_q[k];
            // Deblocking uses raster order. Entry zero counts the separate I16 DC levels.
            recon_luma_nz_4x4[k] =
                tc_q[1 + LUMA_RASTER_TO_SPEC[k]] != 5'd0;
        end
    end

    // ---- Sample layout and QP arithmetic ----
    // Edge memory puts the first pixel low. Each column has four Y words and two per chroma plane.
    function automatic logic [7:0] beat_byte(
        input logic [31:0] word,
        input logic [1:0] byte_sel
    );
        unique case (byte_sel)
            2'd0: beat_byte = word[7:0];
            2'd1: beat_byte = word[15:8];
            2'd2: beat_byte = word[23:16];
            default: beat_byte = word[31:24];
        endcase
    endfunction

    function automatic logic [EDGE_AW-1:0] y_edge_addr(
        input logic [MB_X_W-1:0] x,
        input logic [1:0] word_idx
    );
        begin
            y_edge_addr = EDGE_AW'(int'(x) * 4 + int'(word_idx));
        end
    endfunction

    function automatic logic [EDGE_AW-1:0] c_edge_addr(
        input logic is_cr,
        input logic [MB_X_W-1:0] x,
        input logic word_idx
    );
        int unsigned base;
        begin
            base = is_cr ? (2 * W_MBS) : 0;
            c_edge_addr = EDGE_AW'(base + int'(x) * 2 + int'(word_idx));
        end
    endfunction

    // With zero chroma offset the chroma QP follows luma up to 29, then levels off at 39.
    function automatic logic [5:0] chroma_qp_from_luma(input logic [5:0] qp_y);
        begin
            unique case (qp_y)
                6'd30: chroma_qp_from_luma = 6'd29;
                6'd31: chroma_qp_from_luma = 6'd30;
                6'd32: chroma_qp_from_luma = 6'd31;
                6'd33: chroma_qp_from_luma = 6'd32;
                6'd34: chroma_qp_from_luma = 6'd32;
                6'd35: chroma_qp_from_luma = 6'd33;
                6'd36: chroma_qp_from_luma = 6'd34;
                6'd37: chroma_qp_from_luma = 6'd34;
                6'd38: chroma_qp_from_luma = 6'd35;
                6'd39: chroma_qp_from_luma = 6'd35;
                6'd40: chroma_qp_from_luma = 6'd36;
                6'd41: chroma_qp_from_luma = 6'd36;
                6'd42: chroma_qp_from_luma = 6'd37;
                6'd43: chroma_qp_from_luma = 6'd37;
                6'd44: chroma_qp_from_luma = 6'd37;
                6'd45: chroma_qp_from_luma = 6'd38;
                6'd46: chroma_qp_from_luma = 6'd38;
                6'd47: chroma_qp_from_luma = 6'd38;
                6'd48: chroma_qp_from_luma = 6'd39;
                6'd49: chroma_qp_from_luma = 6'd39;
                6'd50: chroma_qp_from_luma = 6'd39;
                6'd51: chroma_qp_from_luma = 6'd39;
                default: chroma_qp_from_luma = qp_y;
            endcase
        end
    endfunction

    // Wrap into the syntax range -26..25. Both +26 and -26 are coded as -26.
    function automatic logic signed [6:0] wrapped_mb_qp_delta(
        input logic [5:0] requested,
        input logic [5:0] previous
    );
        logic signed [7:0] difference;
        begin
            difference = $signed({1'b0, requested}) -
                         $signed({1'b0, previous});
            if (difference > 8'sd25)
                difference = difference - 8'sd52;
            else if (difference < -8'sd26)
                difference = difference + 8'sd52;
            wrapped_mb_qp_delta = difference[6:0];
        end
    endfunction

    // ---- Bottom row for the next strip ----
    // Keep eight counts in spatial order and pack the four luma modes in pairs.
    function automatic logic [4:0] ncm_tc_for_field(input logic [2:0] field);
        begin
            ncm_tc_for_field = tc_q[ROW_TC_SYNTAX_INDEX[field]];
        end
    endfunction

    // The lower nibble holds the even column. Use 0xF for every class other than I4x4.
    function automatic logic [7:0] ncm_mode_byte(input logic b);
        logic [3:0] col_lo;
        logic [3:0] col_hi;
        begin
            col_lo = b ? 4'd2 : 4'd0;
            col_hi = b ? 4'd3 : 4'd1;
            ncm_mode_byte = {
                mb_is_inxn_q ? i4_chosen_mode_q[LUMA_RASTER_TO_SPEC[4'd12 + col_hi]]
                             : 4'hF,
                mb_is_inxn_q ? i4_chosen_mode_q[LUMA_RASTER_TO_SPEC[4'd12 + col_lo]]
                             : 4'hF
            };
        end
    endfunction

    function automatic logic [31:0] recon_to_row_word(input logic [31:0] word);
        begin
            recon_to_row_word = {word[7:0], word[15:8], word[23:16], word[31:24]};
        end
    endfunction

    // ---- Shared source read port ----
    // Choose the address for the next clock. A tail request reserves four consecutive words.
    // The front retries a blocked chroma or luma load without advancing its index. Only the
    // grant is registered here.
    logic [6:0] intra_pred_beat_next;
    logic [6:0] inter_pred_beat_next;
    logic [1:0] eval_regen_row_next;
    logic [6:0] tail_word_next;
    logic       tail_need_next;
    logic [6:0] front_word_next;
    logic       front_need_next;

    // Convert a predictor beat in block order to a row of four samples in source raster order.
    function automatic logic [6:0] canon_beat_raster_word(input logic [6:0] beat);
        logic [3:0] bibj;
        begin
            if (beat < 7'd64) begin
                bibj = LUMA_SPEC_BI_BJ[beat[5:2]];
                canon_beat_raster_word = {1'b0, bibj[3:2], beat[1:0], bibj[1:0]};
            end else begin
                // Cb occupies words 64..79 and Cr occupies 80..95.
                bibj = CHROMA_SPEC_BI_BJ[beat[3:2]];
                canon_beat_raster_word = {2'b10, (beat >= 7'd80), bibj[2],
                                          beat[1:0], bibj[0]};
            end
        end
    endfunction

    always_comb begin
        logic [3:0] regen_bibj;
        logic [5:0] load_idx_next;
        logic [6:0] prev_idx_next;

        tail_need_next = rs_owner && rs_claim;
        tail_word_next = canon_beat_raster_word(
            mb_is_p16_q ? inter_pred_beat_next : intra_pred_beat_next);
        regen_bibj = LUMA_SPEC_BI_BJ[i4_cur_blk];
        if (rs_i4_luma)
            tail_word_next = {1'b0, regen_bibj[3:2], eval_regen_row_next,
                              regen_bibj[1:0]};

        load_idx_next = f_load_fire_c ? mb_load_idx_q + 6'd1 : mb_load_idx_q;
        prev_idx_next = f_prev_fire_c ? preview_load_idx_q + 7'd1 : preview_load_idx_q;
        front_need_next = 1'b0;
        front_word_next = 7'd0;
        if ((f_state_q == F_LOAD_MB) &&
            !(f_load_fire_c && (mb_load_idx_q == 6'(MB_LOAD_BEATS - 1))) &&
            (load_idx_next >= 6'd16)) begin
            front_need_next = 1'b1;
            front_word_next = 7'd64 + 7'(load_idx_next - 6'd16);
        end
        if ((f_state_q == F_PREVIEW_LOAD) &&
            (prev_idx_next >= 7'd4) && (prev_idx_next < 7'd68)) begin
            front_need_next = 1'b1;
            front_word_next = {1'b0, 6'(prev_idx_next - 7'd4)};
        end
    end

    logic [8:0] src_addr_d;
    always_comb begin
        src_addr_d = {source_slot_q, tail_word_next};
        if (!tail_need_next && front_need_next)
            src_addr_d = {f_slot_q, front_word_next};
    end

    always_ff @(posedge clk) begin
        if (rst || frame_start) begin
            src_front_grant_q <= 1'b0;
        end else begin
            src_front_grant_q <= front_need_next && !tail_need_next;
        end
    end
    assign src_rd_addr = src_addr_d;

    // Within the macroblock each reconstructed luma row spans four words.
    function automatic logic [5:0] i4_scratch_addr(
        input logic [1:0] bi,
        input logic [1:0] bj,
        input logic [1:0] row
    );
        int unsigned a;
        begin
            a = (int'(bi) * 4 + int'(row)) * 4 + int'(bj);
            i4_scratch_addr = 6'(a);
        end
    endfunction

    logic [MB_X_W-1:0] f_next_mb_x;

    // At the right boundary repeat a legal address. The availability flag excludes its data.
    always_comb begin
        f_next_mb_x = f_mb_x_q;
        if (int'(f_mb_x_q) + 1 < W_MBS)
            f_next_mb_x = MB_X_W'(int'(f_mb_x_q) + 1);
    end

    // ---- Coded block pattern and coefficient counts ----
    // I16 uses one luma AC flag. I4x4 and P16x16 signal each 8x8 quadrant separately.
    // Chroma distinguishes no levels, DC only, and any AC.
    always_comb begin
        cbp_luma_ac = 1'b0;
        for (int b = 1; b < 17; b++)
            if (tc_q[b] != 5'd0)
                cbp_luma_ac = 1'b1;

        cbp_luma_4bits = 4'd0;
        for (int k = 0; k < 16; k++)
            if (tc_q[1 + k] != 5'd0)
                cbp_luma_4bits[CBP_QUAD[k]] = 1'b1;

        if ((tc_q[19] != 5'd0) || (tc_q[20] != 5'd0) ||
            (tc_q[21] != 5'd0) || (tc_q[22] != 5'd0) ||
            (tc_q[23] != 5'd0) || (tc_q[24] != 5'd0) ||
            (tc_q[25] != 5'd0) || (tc_q[26] != 5'd0)) begin
            cbp_chroma = 2'd2;
        end else if ((tc_q[17] != 5'd0) || (tc_q[18] != 5'd0)) begin
            cbp_chroma = 2'd1;
        end else begin
            cbp_chroma = 2'd0;
        end

        tc_per_block = '0;
        for (int b = 0; b < 27; b++)
            tc_per_block[b * 5 +: 5] = tc_q[b];
    end

    always_comb begin
        quant_tc_inc = 3'd0;
        quant_tc_index = 5'd0;
        if (rs_run) begin
            // Where DC has its own transform, the AC row has zero in its DC position.
            // Count slots are Y DC, 16 Y blocks, two chroma DC blocks and eight chroma AC blocks.
            quant_tc_index = (rs_kind == 3'd2) ? 5'd0 :
                             (rs_kind == 3'd3) ? 5'd17 + {4'd0, rs_level_blk[0]} :
                             rs_level_blk[4] ? 5'd19 + {2'd0, rs_level_blk[2:0]} :
                                               5'd1 + rs_level_blk;
            for (int lane = 0; lane < 4; lane++)
                if (q_dout[lane] != 18'sd0)
                    quant_tc_inc = quant_tc_inc + 3'd1;
        end
    end

    // ---- Sparse inter luma ----
    // Reuse one counter for each group of four consecutive 4x4 blocks. Register the
    // magnitude tests at the lanes. Count through three and hold at four or more.
    logic [3:0] large_lane_q;
    logic [2:0] row_count_q, quad_count_q;
    logic row_valid_q, last_block_q, last_quad_q, quad_done_q, finish_q;
    logic quad_large_q, kept_q, keep_mb_q, apply_q;
    logic [3:0] sparse_q, drop_luma_q;

    wire drop_row = frame_drop && mb_is_p16_q && rs_level && !rs_level_blk[4] && rs_kind == 3'd0;
    wire keep_quad = quad_large_q || (quad_count_q >= 3'd2);

    always_ff @(posedge clk) begin
        for (int l = 0; l < 4; l++)
            large_lane_q[l] <= (q_dout[l] > 18'sd1) || (q_dout[l] < -18'sd1);
        row_count_q <= quant_tc_inc;
        last_block_q <= rs_level_blk[1:0] == 2'd3;
        last_quad_q <= rs_level_blk[3:2] == 2'd3;

        if (rst || frame_start || mb_decided) begin
            row_valid_q <= 1'b0;
            quad_done_q <= 1'b0;
            finish_q <= 1'b0;
            apply_q <= 1'b0;
            quad_count_q <= 3'd0;
            quad_large_q <= 1'b0;
            kept_q <= 1'b0;
            keep_mb_q <= 1'b0;
            sparse_q <= 4'd0;
            drop_luma_q <= 4'd0;
        end else begin
            row_valid_q <= drop_row;
            apply_q <= finish_q;
            if (apply_q)
                drop_luma_q <= keep_mb_q ? sparse_q : 4'hf;
            // Each block ends with a gap. Finish the quadrant after its last row.
            quad_done_q <= row_valid_q && last_block_q && !drop_row;
            finish_q <= row_valid_q && last_block_q && last_quad_q && !drop_row;
            if (row_valid_q) begin
                if (!quad_count_q[2])
                    quad_count_q <= quad_count_q + row_count_q;
                quad_large_q <= quad_large_q || (|large_lane_q);
            end else if (quad_done_q) begin
                quad_count_q <= 3'd0;
                quad_large_q <= 1'b0;
                sparse_q <= {!keep_quad, sparse_q[3:1]};
                // Two surviving quadrants without large levels have at least four levels.
                kept_q <= kept_q || keep_quad;
                keep_mb_q <= keep_mb_q || quad_large_q || quad_count_q[2] || (kept_q && keep_quad);
            end
        end
    end

    // ---- Row context ----
    // The front reads the preceding strip. Each accepted bottom row replaces one edge word
    // for the next strip. After reconstruction the tail writes one count or mode byte per clock.
    always_comb begin
        logic [3:0] recon_luma_bibj;
        logic [3:0] recon_chroma_bibj;
        logic       recon_is_luma;
        logic       recon_is_cr;

        recon_luma_bibj = LUMA_SPEC_BI_BJ[recon_tag[3:0]];
        recon_chroma_bibj = CHROMA_SPEC_BI_BJ[recon_tag[1:0]];
        recon_row_idx = recon_row;
        recon_is_luma = (recon_tag < 5'd16);
        recon_is_cr = (recon_tag >= 5'd20);
        recon_bi = recon_is_luma ? recon_luma_bibj[3:2]
                                 : recon_chroma_bibj[3:2];
        recon_bj = recon_is_luma ? recon_luma_bibj[1:0]
                                 : recon_chroma_bibj[1:0];
        recon_row_fire = recon_valid && recon_ready;

        row_edge_y_we = 1'b0;
        row_edge_y_waddr = '0;
        row_edge_y_wdata = 32'd0;
        row_edge_y_raddr = '0;
        row_edge_c_we = 1'b0;
        row_edge_c_waddr = '0;
        row_edge_c_wdata = 32'd0;
        row_edge_c_raddr = '0;
        row_ncm_we = 1'b0;
        row_ncm_waddr = '0;
        row_ncm_wdata = 8'd0;
        row_ncm_raddr = '0;

        if (f_state_q == F_EDGE_ISSUE) begin
            unique case (edge_step_q)
                5'd0, 5'd1, 5'd2, 5'd3:
                    row_edge_y_raddr =
                        y_edge_addr(f_mb_x_q, edge_step_q[1:0]);
                // Prediction needs only the first word above right. Steps 5..7 have no other effect.
                5'd4, 5'd5, 5'd6, 5'd7:
                    row_edge_y_raddr =
                        y_edge_addr(f_next_mb_x, edge_step_q[1:0]);
                5'd8, 5'd9:
                    row_edge_c_raddr =
                        c_edge_addr(1'b0, f_mb_x_q, edge_step_q[0]);
                5'd10, 5'd11:
                    row_edge_c_raddr =
                        c_edge_addr(1'b1, f_mb_x_q, edge_step_q[0]);
                // The two mode bytes follow the entire row of counts in memory.
                5'd12, 5'd13:
                    row_ncm_raddr = NCM_AW'(8 * W_MBS +
                                            int'(f_mb_x_q) * 2 +
                                            int'(edge_step_q[0]));
                // Save the counts above before this column is overwritten.
                5'd14, 5'd15, 5'd16, 5'd17,
                5'd18, 5'd19, 5'd20, 5'd21:
                    row_ncm_raddr = NCM_AW'(int'(f_mb_x_q) * 8 +
                                            int'($unsigned(edge_step_q)) - 14);
                default:
                    row_edge_y_raddr = '0;
            endcase
        end

        if (recon_row_fire) begin
            if (recon_is_luma) begin
                if ((recon_bi == 2'd3) && (recon_row_idx == 2'd3)) begin
                    row_edge_y_we = 1'b1;
                    row_edge_y_waddr = y_edge_addr(cur_mb_x_q, recon_bj);
                    row_edge_y_wdata = recon_to_row_word(recon_pixels);
                end
            end else begin
                if ((recon_bi == 2'd1) && (recon_row_idx == 2'd3)) begin
                    row_edge_c_we = 1'b1;
                    row_edge_c_waddr =
                        c_edge_addr(recon_is_cr, cur_mb_x_q, recon_bj[0]);
                    row_edge_c_wdata = recon_to_row_word(recon_pixels);
                end
            end
        end

        if (state_q == ST_RECON_NCM_WRITE) begin
            row_ncm_we = !rst && !frame_start;
            // Separate strides keep the mode bytes clear of the next column's counts.
            if (recon_ncm_field_q < 4'd8) begin
                row_ncm_waddr = NCM_AW'(int'(cur_mb_x_q) * 8 +
                                        int'($unsigned(recon_ncm_field_q)));
                row_ncm_wdata =
                    {3'd0, ncm_tc_for_field(recon_ncm_field_q[2:0])};
            end else begin
                row_ncm_waddr = NCM_AW'(8 * W_MBS + int'(cur_mb_x_q) * 2 +
                                        (int'($unsigned(recon_ncm_field_q)) - 8));
                row_ncm_wdata = ncm_mode_byte(recon_ncm_field_q[0]);
            end
        end
    end

    // The rightmost sample of each right-edge word is the low byte on the reconstruction port.
    always_ff @(posedge clk) begin
        if (recon_row_fire) begin
            if ((recon_tag < 5'd16) && (recon_bj == 2'd3))
                next_left_y_q[{recon_bi, recon_row_idx}] <= recon_pixels[7:0];
            if ((recon_tag >= 5'd16) && (recon_tag < 5'd20) && (recon_bj == 2'd1))
                next_left_cb_q[{recon_bi[0], recon_row_idx}] <= recon_pixels[7:0];
            if ((recon_tag >= 5'd20) && (recon_bj == 2'd1))
                next_left_cr_q[{recon_bi[0], recon_row_idx}] <= recon_pixels[7:0];
        end
    end

    // ---- Front edge storage ----
    // Save aligned words for both load sequences alongside the parallel samples for adoption.
    (* ram_style = "distributed" *) logic [31:0] front_top [0:11];
    always_ff @(posedge clk)
        if (f_state_q == F_EDGE_CAPTURE && edge_step_q < 5'd12)
            front_top[edge_step_q[3:0]] <= edge_step_q[3] ? row_edge_c_rdata : row_edge_y_rdata;

    // Top words 0..3 Y, 4..7 above right (5..7 unused), 8..9 Cb, 10..11 Cr. Left words 0..3 Y, 4..5 Cb, 6..7 Cr.
    wire [2:0] edge_word = (f_state_q == F_PREVIEW_LOAD) ?
        {1'b0, preview_load_idx_q[1:0]} :
        {mb_load_idx_q[3], mb_load_idx_q[3] ? mb_load_idx_q[2] : mb_load_idx_q[1],
         mb_load_idx_q[0]};
    wire [3:0] top_word_addr = {edge_word[2],
        (f_state_q == F_PREVIEW_LOAD) && preview_load_idx_q[3], edge_word[1:0]};
    wire [31:0] front_top_word = front_top[top_word_addr];

    // The left edge of the evaluation is the right source column of the preceding macroblock,
    // so the front need not wait for its reconstruction. Each load reads this column before it
    // overwrites it with its own. Four byte lanes let the front read four vertically adjacent
    // pixels together.
    wire left_y_we = f_prev_fire_c && preview_load_idx_q >= 7'd4 &&
                     preview_load_idx_q < 7'd68 && preview_load_idx_q[1:0] == 2'b11;
    wire left_c_we = f_load_fire_c && mb_load_idx_q >= 6'd16 &&
                     mb_load_idx_q < 6'd48 && mb_load_idx_q[0];
    wire [4:0] left_dst = left_c_we ? {1'b1, mb_load_idx_q[5], mb_load_idx_q[3:1]} :
                                      {1'b0, preview_load_idx_q[5:2] - 4'd1};
    wire [31:0] front_left_word;
    for (genvar lane = 0; lane < 4; lane++) begin : g_source_column
        (* ram_style = "distributed" *) logic [7:0] pixels [0:7];
        logic [7:0] present_q;
        wire we = (left_y_we || left_c_we) && left_dst[1:0] == lane;
        always_ff @(posedge clk) begin
            if (we)
                pixels[left_dst[4:2]] <= src_rd_data[31:24];
            if (rst || frame_start)
                present_q <= '0;
            else if (we)
                present_q[left_dst[4:2]] <= 1'b1;
        end
        assign front_left_word[8*lane +: 8] = present_q[edge_word] ? pixels[edge_word] : 8'd0;
    end

    // ---- Shared I4x4 ring ----
    // A rebuild uses reconstructed neighbours and has priority over a front preview.
    wire tail_regen_req_c = rs_owner && rs_i4_req;
    // With immediate acceptance, I4x4 rebuilds start 30 clocks apart. Age zero is the
    // clock after acceptance. Allow preview starts only at ages 6..15 during luma.
    wire rs_preview_window = !mb_decided && !rs_i4_req &&
                             tail_blk_age_q >= 6'd6 && tail_blk_age_q < 6'd16;
    wire tail_regen_soon_c = rs_i4_luma ? !rs_preview_window : tail_regen_req_c;

    always_comb begin
        eval_load_we = 1'b0;
        eval_load_bank = 4'd0;
        eval_load_addr = 6'd0;
        eval_load_data = 32'd0;
        eval_start = 1'b0;
        eval_blk = block_idx_q;
        eval_preview_mode = 1'b1;
        eval_top_av = f_top_av_q;
        eval_top_right_av = f_top_right_av_q;
        eval_left_av = f_left_av_q;
        eval_corner_av = f_top_av_q && f_left_av_q;
        eval_corner_px = f_corner_y_q;
        eval_mb_eval_start = 1'b0;
        eval_i16_top_av = f_top_av_q;
        eval_i16_left_av = f_left_av_q;
        eval_scratch_we = 1'b0;
        eval_scratch_addr = 6'd0;
        eval_scratch_data = 32'd0;

        // Load top and left edges for each plane, then the 16 source words of Cb and 16 of Cr.
        if (f_load_fire_c) begin
            eval_load_we = 1'b1;
            if (mb_load_idx_q < 6'd4) begin
                eval_load_bank = 4'd5;
                eval_load_addr = mb_load_idx_q;
                eval_load_data = front_top_word;
            end else if (mb_load_idx_q < 6'd8) begin
                eval_load_bank = 4'd6;
                eval_load_addr = mb_load_idx_q - 6'd4;
                eval_load_data = front_left_word;
            end else if (mb_load_idx_q < 6'd10) begin
                eval_load_bank = 4'd7;
                eval_load_addr = mb_load_idx_q - 6'd8;
                eval_load_data = front_top_word;
            end else if (mb_load_idx_q < 6'd12) begin
                eval_load_bank = 4'd8;
                eval_load_addr = mb_load_idx_q - 6'd10;
                eval_load_data = front_left_word;
            end else if (mb_load_idx_q < 6'd14) begin
                eval_load_bank = 4'd9;
                eval_load_addr = mb_load_idx_q - 6'd12;
                eval_load_data = front_top_word;
            end else if (mb_load_idx_q < 6'd16) begin
                eval_load_bank = 4'd10;
                eval_load_addr = mb_load_idx_q - 6'd14;
                eval_load_data = front_left_word;
            end else if (mb_load_idx_q < 6'd32) begin
                eval_load_bank = 4'd11;
                eval_load_addr = mb_load_idx_q - 6'd16;
                eval_load_data = src_rd_data;
            end else begin
                eval_load_bank = 4'd12;
                eval_load_addr = mb_load_idx_q - 6'd32;
                eval_load_data = src_rd_data;
            end
        end

        if ((f_state_q == F_MB_START_0) || (f_state_q == F_MB_START_1))
            eval_mb_eval_start = 1'b1;

        // Read the left edge before the 64 luma words overwrite it with this macroblock's
        // right column. Finish with the top and top-right edges for all 16 previews.
        if (f_prev_fire_c) begin
            eval_load_we = 1'b1;
            if (preview_load_idx_q < 7'd4) begin
                eval_load_bank = 4'd4;
                eval_load_addr = 6'(preview_load_idx_q);
                eval_load_data = front_left_word;
            end else if (preview_load_idx_q < 7'd68) begin
                eval_load_bank = 4'd0;
                eval_load_addr = 6'(preview_load_idx_q - 7'd4);
                eval_load_data = src_rd_data;
            end else if (preview_load_idx_q < 7'd72) begin
                eval_load_bank = 4'd2;
                eval_load_addr = 6'(preview_load_idx_q - 7'd68);
                eval_load_data = front_top_word;
            end else begin
                eval_load_bank = 4'd3;
                eval_load_addr = 6'(preview_load_idx_q - 7'd72);
                eval_load_data = front_top_word;
            end
        end

        if ((f_state_q == F_BLOCK_START) && !tail_regen_soon_c)
            eval_start = 1'b1;

        if (tail_regen_req_c) begin
            eval_blk = i4_cur_blk;
            eval_preview_mode = 1'b0;
            eval_top_av = top_av_q;
            eval_top_right_av = top_right_av_q;
            eval_left_av = left_av_q;
            eval_corner_av = top_av_q && left_av_q;
            eval_corner_px = corner_y_q;
        end

        // Save every reconstructed luma row for later blocks in visit order.
        if (mb_is_inxn_q &&
            (recon_tag < 5'd16) &&
            recon_row_fire) begin
            eval_scratch_we = 1'b1;
            eval_scratch_addr = i4_scratch_addr(recon_bi, recon_bj, recon_row_idx);
            eval_scratch_data = recon_to_row_word(recon_pixels);
        end
    end

    always_comb begin
        eval_regen_start = tail_regen_req_c;
        eval_regen_mode = i4_chosen_mode_q[i4_cur_blk];
    end

    // ---- Most probable I4x4 mode ----
    // If either neighbour is unavailable, predict DC. Otherwise take the smaller mode number,
    // substituting DC for each available neighbour without an I4x4 mode. Selector bit 4 picks
    // a local block. For external neighbours the index gives a left row or a top column.
    always_comb begin
        logic [4:0] left_src;
        logic [4:0] top_src;
        logic       left_avail_mb;
        logic       top_avail_mb;
        logic [3:0] mode_a;
        logic [3:0] mode_b;
        logic [3:0] clip_a;
        logic [3:0] clip_b;

        left_src = INXN_LEFT_SRC[i4_cur_blk];
        top_src  = INXN_TOP_SRC[i4_cur_blk];

        left_avail_mb = left_src[4] ? 1'b1 : left_av_q;
        top_avail_mb  = top_src[4]  ? 1'b1 : top_av_q;

        mode_a = left_src[4] ? i4_chosen_mode_q[left_src[3:0]]
                             : left_modes_q[left_src[1:0]];
        mode_b = top_src[4] ? i4_chosen_mode_q[top_src[3:0]]
                            : (top_src[0]
                               ? ncm_top_byte_q[top_src[1]][7:4]
                               : ncm_top_byte_q[top_src[1]][3:0]);

        clip_a = (mode_a < 4'hF) ? mode_a : 4'd2;
        clip_b = (mode_b < 4'hF) ? mode_b : 4'd2;

        i4_pred_c = (!left_avail_mb || !top_avail_mb) ? 4'd2
                   : ((clip_a < clip_b) ? clip_a : clip_b);
    end

    // ---- Neighbour storage and prediction ----
    // The evaluator handles the front's comparisons and the tail's I4x4 luma predictions.
    // The separate intra predictor supplies I16 luma and all intra chroma.
    row_context #(.W_MBS(W_MBS)) u_row_context (
        .clk(clk),
        .edge_y_we(row_edge_y_we),
        .edge_y_waddr(row_edge_y_waddr),
        .edge_y_wdata(row_edge_y_wdata),
        .edge_c_we(row_edge_c_we),
        .edge_c_waddr(row_edge_c_waddr),
        .edge_c_wdata(row_edge_c_wdata),
        .edge_y_raddr(row_edge_y_raddr),
        .edge_y_rdata(row_edge_y_rdata),
        .edge_c_raddr(row_edge_c_raddr),
        .edge_c_rdata(row_edge_c_rdata),
        .ncm_we(row_ncm_we),
        .ncm_waddr(row_ncm_waddr),
        .ncm_wdata(row_ncm_wdata),
        .ncm_raddr(row_ncm_raddr),
        .ncm_rdata(row_ncm_rdata)
    );

    eval_engine u_eval_engine (
        .clk(clk),
        .rst(rst || frame_start),
        .load_we(eval_load_we),
        .load_bank(eval_load_bank),
        .load_addr(eval_load_addr),
        .load_data(eval_load_data),
        .scratch_we(eval_scratch_we),
        .scratch_addr(eval_scratch_addr),
        .scratch_data(eval_scratch_data),
        .tail_top(t_top_flat),
        .tail_top_right(t_top_right_flat),
        .tail_left(t_left_flat),
        .mb_tag(f_tag_q),
        .start_accepted(eval_start_accepted),
        .regen_accepted(eval_regen_accepted),
        .start(eval_start),
        .blk(eval_blk),
        .preview_mode(eval_preview_mode),
        .top_av(eval_top_av),
        .top_right_av(eval_top_right_av),
        .left_av(eval_left_av),
        .corner_av(eval_corner_av),
        .corner_px(eval_corner_px),
        .mb_eval_start(eval_mb_eval_start),
        .i16_top_av(eval_i16_top_av),
        .i16_left_av(eval_i16_left_av),
        .done(eval_done),
        .done_blk(eval_done_blk),
        .best_mode_q(eval_best_mode_q),
        .mb_eval_done(eval_mb_eval_done),
        .i16_best_q(eval_i16_best_q),
        .i16_best_sad(eval_i16_best_sad),
        .chroma_best_q(eval_chroma_best_q),
        .inxn_preview_sum_q(eval_inxn_preview_sum_q),
        .regen_start(eval_regen_start),
        .regen_mode(eval_regen_mode),
        .regen_valid(eval_regen_valid),
        .regen_row_next(eval_regen_row_next),
        .regen_px(eval_regen_px)
    );

    intra_predictor u_intra_predictor (
        .clk(clk),
        .rst(rst || frame_start),
        .start(pred_start && !mb_is_p16_q),
        .i16_mode(i16_mode_q),
        .chroma_mode(chroma_mode_q),
        .top_av(top_av_q),
        .left_av(left_av_q),
        .top_y(t_top_y_q),
        .left_y(left_y_q),
        .top_cb(t_top_cb_q),
        .left_cb(left_cb_q),
        .top_cr(t_top_cr_q),
        .left_cr(left_cr_q),
        .pred_ready(pred_ready),
        .pred_valid(intra_pred_valid),
        .pred_plane(intra_pred_plane),
        .pred_px(intra_pred_px),
        .pred_beat_next(intra_pred_beat_next)
    );

    // Present the front's slot while the tail is free, so that word zero is ready at the first
    // block request.
    wire pred_prefetch_next = (state_q == ST_COMMIT_HANDOFF) ||
        (state_q == ST_IDLE) || (state_q == ST_FRAME_DONE);
    inter_pred_store u_inter_pred_store (
        .clk(clk),
        .rst(rst || frame_start),
        .slot(pred_prefetch_next ? f_pred_slot_q : pred_slot_q),
        .pred_rd_addr(pred_rd_addr),
        .pred_rd_data(pred_rd_data),
        .start(pred_start && mb_is_p16_q),
        .pred_ready(pred_ready),
        .pred_valid(inter_pred_valid),
        .pred_plane(inter_pred_plane),
        .pred_px(inter_pred_px),
        .pred_beat_next(inter_pred_beat_next),
        .done(inter_pred_done)
    );

    // ---- Residual path ----
    // A block request in clock n claims source addresses in n..n+3. Take the matching
    // source and predictor rows together in n+1..n+4.
    wire flush = rst || frame_start;
    logic [3:0] requests_q;
    logic last_q;
    always_ff @(posedge clk) begin
        if (flush) begin
            requests_q <= 4'd0;
            last_q <= 1'b0;
        end else begin
            requests_q <= {requests_q[2:0], rs_req};
            last_q <= rs_recon_valid && (rs_recon_blk == 5'd23) &&
                      (rs_recon_row == 2'd3);
        end
    end
    assign rs_claim = rs_req || (|requests_q[2:0]);
    assign rs_ready = |requests_q;
    assign rs_last_q = last_q;

    wire u_in_valid, u_in_single, u_pre_valid, u_valid;
    wire [1:0] u_in_mode, u_in_post, u_pre_idx, u_idx;
    wire [7:0] u_in_tag, u_pre_tag, u_tag;
    wire signed [17:0] u_in_row [4], u_row [4];
    wire [31:0] rs_prediction = rs_i4_luma ?
        {eval_regen_px[3], eval_regen_px[2], eval_regen_px[1], eval_regen_px[0]} :
        {pred_px[3], pred_px[2], pred_px[1], pred_px[0]};
    resid_stream u_loop (
        .clk, .rst(flush), .mb_start(rs_start), .mb_class(rs_i4 ? 2'd1 : rs_i16 ? 2'd0 : 2'd2),
        .qp_y(requested_qp_q), .qp_c(chroma_qp_from_luma(requested_qp_q)), .drop_luma(drop_luma_q),
        .i4_req(rs_i4_req), .eval_regen_accepted(eval_regen_accepted),
        .fwd_req(rs_req), .fwd_blk(rs_blk), .row_valid(rs_take),
        .src_row(src_rd_data),
        .pred_row(rs_prediction),
        .lvl_valid(rs_level), .lvl_kind(rs_kind), .lvl_blk(rs_level_blk),
        .recon_ready, .recon_valid(rs_recon_valid), .recon_blk(rs_recon_blk),
        .recon_row(rs_recon_row), .recon_pixels(rs_pixels),
        .u_in_valid, .u_in_single, .u_in_mode, .u_in_post, .u_in_tag, .u_in_row,
        .u_pre_valid, .u_pre_idx, .u_pre_tag, .u_valid, .u_idx, .u_tag, .u_row,
        .l_in_qp(rs_qp), .l_in_valid(rs_q_valid),
        .l_in_iquant(rs_q_iq), .l_in_dcmode(rs_q_dc), .l_in_intra(rs_q_intra),
        .l_in_dciq(rs_dciq), .l_in_cls(rs_cls), .l_in(rs_din),
        .l_valid(q_out_valid && rs_owner), .l_dout(q_dout),
        .handoff_fire, .ql_we(rs_we), .ql_lane_we(rs_lane_we),
        .ql_row(rs_row), .ql_wdata(rs_wdata), .ql_rd(rs_rd), .ql_rdata(ql_a_rdata)
    );
    xform_rc u_unit (
        .clk, .rst(flush), .in_valid(u_in_valid), .in_single(u_in_single),
        .in_mode(u_in_mode), .in_post(u_in_post), .in_tag(u_in_tag), .in_row(u_in_row),
        .pre_valid(u_pre_valid), .pre_idx(u_pre_idx), .pre_tag(u_pre_tag),
        .out_valid(u_valid), .out_idx(u_idx), .out_tag(u_tag), .out_row(u_row)
    );

    // I4x4 and P16x16 have no separate luma DC block. Clear its four rows during the
    // source reads for block 2, when the level memory port is free.
    wire [1:0] rs_clear_row = rs_i4 ? eval_regen_row_next : inter_pred_beat_next[1:0];
    wire rs_zero = !rst && !frame_start && !rs_i16 && rs_claim && (rs_blk == 5'd2);
    assign ql_a_we = rs_owner && (rs_we || rs_zero);
    assign ql_a_rd = rs_owner && rs_rd;
    assign ql_a_lane_we = rs_owner ? (rs_zero ? 4'hf : rs_lane_we) : 4'd0;
    wire [1:0] lane_cls [4];
    wire signed [17:0] lane_din [4];
    for (genvar l = 0; l < 4; l++) begin : g_tail_ports
        assign ql_a_row[l] = (rs_zero ? 7'd94 + {5'd0, rs_clear_row} : rs_row[l]);
        assign ql_a_wdata[l] = (rs_zero ? 16'sd0 : rs_wdata[l]);
        assign lane_cls[l] = rs_cls[l];
        assign lane_din[l] = rs_din[l];
    end

    quant_lanes u_quant_lanes (
        .clk(clk),
        .rst(rst || frame_start),
        .qp_set(rs_owner),
        .qp(rs_qp),
        .beat_valid(rs_owner && rs_q_valid),
        .op_iquant(rs_q_iq),
        .dc_mode(rs_q_dc),
        .intra_rounding(rs_q_intra),
        .dc_iq(rs_dciq),
        .cls(lane_cls),
        .din(lane_din),
        .out_valid(q_out_valid),
        .dout(q_dout)
    );

    // Port A serves the residual path. Port B reads the bank handed to the entropy coder.
    qlevel_bank u_qlevel_bank (
        .clk(clk),
        .rst(rst),
        .handoff(handoff_fire),
        .entropy_release(qlevel_release),
        .a_we(ql_a_we),
        .a_lane_we(ql_a_lane_we),
        .a_row(ql_a_row),
        .a_wdata(ql_a_wdata),
        .a_rd(ql_a_rd),
        .a_rdata(ql_a_rdata),
        .b_index(qlevel_b_index),
        .b_rdata(qlevel_b_rdata),
        .ownership_violation_q(qlevel_ownership_violation_q)
    );

    // ---- Reconstruction tail ----
    // The tail writes the bottom samples to the row memories while it reconstructs the rows. After
    // the last row it writes eight counts and two mode bytes, signals deblocking and waits for the
    // coder.
    integer i;
    always_ff @(posedge clk) begin
        if (rst) begin
            state_q <= ST_IDLE;
            cur_mb_x_q <= '0;
            cur_mb_y_q <= '0;
            cur_mb_idx_q <= '0;
            requested_qp_q <= 6'd0;
            mb_mv_is_skip_q <= 1'b0;
            mb_conv_skip_q <= 1'b0;
            qpy_prev_q <= 6'd0;
            mb_qp_delta_q <= 7'sd0;
            mb_is_p16_q <= 1'b0;
            mb_mv_l0_x_q <= 16'sd0;
            mb_mv_l0_y_q <= 16'sd0;
            mb_mvd_l0_x_q <= 16'sd0;
            mb_mvd_l0_y_q <= 16'sd0;
            top_av_q <= 1'b0;
            top_right_av_q <= 1'b0;
            left_av_q <= 1'b0;
            corner_y_q <= 8'd0;
            mb_decided <= 1'b0;
            mb_idx <= '0;
            mb_x <= '0;
            mb_y <= '0;
            mb_flags <= '0;
            i16_mode_q <= 2'd0;
            chroma_mode_q <= 2'd0;
            tail_blk_age_q <= 6'd0;
            for (i = 0; i < 16; i = i + 1) begin
                t_top_y_q[i] <= 8'd0;
                left_y_q[i] <= 8'd0;
            end
            for (i = 0; i < 4; i = i + 1) t_top_right_y_q[i] <= 8'd0;
            for (i = 0; i < 8; i = i + 1) begin
                t_top_cb_q[i] <= 8'd0;
                t_top_cr_q[i] <= 8'd0;
                left_cb_q[i] <= 8'd0;
                left_cr_q[i] <= 8'd0;
            end
            handoff <= 1'b0;
            recon_mb_done <= 1'b0;
            recon_ncm_field_q <= 4'd0;
            mb_is_inxn_q <= 1'b0;
            top_tc_snapshot_q <= '0;
            for (i = 0; i < 2; i = i + 1)
                ncm_top_byte_q[i] <= 8'd0;
            for (i = 0; i < 4; i = i + 1) begin
                left_modes_q[i] <= 4'hF;
            end
            for (i = 0; i < 16; i = i + 1) begin
                i4_chosen_mode_q[i] <= 4'd0;
                i4_pred_mode_q[i] <= 4'd0;
            end
            for (i = 0; i < 27; i = i + 1)
                tc_q[i] <= 5'd0;
        end else begin
            mb_decided <= 1'b0;
            handoff <= 1'b0;
            recon_mb_done <= 1'b0;
            if (eval_regen_accepted)
                tail_blk_age_q <= 6'd0;
            else if (tail_blk_age_q != 6'd63)
                tail_blk_age_q <= tail_blk_age_q + 6'd1;

            if (frame_start) begin
                state_q <= ST_IDLE;
                cur_mb_x_q <= '0;
                cur_mb_y_q <= '0;
                cur_mb_idx_q <= '0;
                requested_qp_q <= frame_qp;
                mb_mv_is_skip_q <= 1'b0;
                mb_conv_skip_q <= 1'b0;
                qpy_prev_q <= frame_qp;
                mb_qp_delta_q <= 7'sd0;
                mb_is_p16_q <= 1'b0;
                mb_mv_l0_x_q <= 16'sd0;
                mb_mv_l0_y_q <= 16'sd0;
                mb_mvd_l0_x_q <= 16'sd0;
                mb_mvd_l0_y_q <= 16'sd0;
                recon_ncm_field_q <= 4'd0;
                for (i = 0; i < 4; i = i + 1)
                    left_modes_q[i] <= 4'hF;
                for (i = 0; i < 27; i = i + 1)
                    tc_q[i] <= 5'd0;
            end else if (rs_run) begin
                if (mb_decided) begin
                    for (i = 0; i < 27; i = i + 1)
                        tc_q[i] <= 5'd0;
                end else if (rs_level) begin
                    tc_q[quant_tc_index] <= tc_q[quant_tc_index] + {2'b00, quant_tc_inc};
                end else begin
                    // Clear in the gaps during chroma, before reconstruction and handoff.
                    for (i = 0; i < 16; i = i + 1)
                        if (drop_luma_q[i / 4])
                            tc_q[1 + i] <= 5'd0;
                end
                if (rs_i4 && eval_regen_accepted)
                    i4_pred_mode_q[i4_cur_blk] <= i4_pred_c;
                // One clock after the last row, save right-edge modes for the next macroblock.
                if (rs_last_q) begin
                    recon_ncm_field_q <= 4'd0;
                    for (i = 0; i < 4; i = i + 1)
                        left_modes_q[i] <= rs_i4 ? i4_chosen_mode_q[
                            LUMA_RASTER_TO_SPEC[{i[1:0], 2'd3}]] : 4'hF;
                    state_q <= ST_RECON_NCM_WRITE;
                end
            end else begin
                unique case (state_q)
                    // Combine the front's top samples and modes with the preceding tail's right edge.
                    ST_IDLE: begin
                        if (adopt_c) begin
                            cur_mb_x_q <= f_mb_x_q;
                            cur_mb_y_q <= f_mb_y_q;
                            cur_mb_idx_q <= f_mb_idx_q;
                            requested_qp_q <= f_requested_qp_q;
                            mb_mv_is_skip_q <= f_mv_is_skip_q && f_is_p16_q;
                            mb_conv_skip_q <= 1'b0;
                            mb_is_p16_q <= f_is_p16_q;
                            mb_mv_l0_x_q <= f_mv_x_q;
                            mb_mv_l0_y_q <= f_mv_y_q;
                            mb_mvd_l0_x_q <= f_mvd_x_q;
                            mb_mvd_l0_y_q <= f_mvd_y_q;
                            top_av_q <= f_top_av_q;
                            top_right_av_q <= f_top_right_av_q;
                            left_av_q <= f_left_av_q;
                            corner_y_q <= f_corner_y_q;
                            for (i = 0; i < 16; i = i + 1) begin
                                t_top_y_q[i] <= f_top_y_q[i];
                                left_y_q[i] <= next_left_y_q[i];
                                i4_chosen_mode_q[i] <= f_i4_mode_q[i];
                            end
                            for (i = 0; i < 4; i = i + 1)
                                t_top_right_y_q[i] <= f_top_right_y_q[i];
                            for (i = 0; i < 8; i = i + 1) begin
                                t_top_cb_q[i] <= f_top_cb_q[i];
                                t_top_cr_q[i] <= f_top_cr_q[i];
                                left_cb_q[i] <= next_left_cb_q[i];
                                left_cr_q[i] <= next_left_cr_q[i];
                            end
                            for (i = 0; i < 2; i = i + 1)
                                ncm_top_byte_q[i] <= f_ncm_top_byte_q[i];
                            top_tc_snapshot_q <= f_top_tc_q;
                            i16_mode_q <= f_i16_mode_q;
                            chroma_mode_q <= f_chroma_mode_q;
                            mb_is_inxn_q <= f_is_inxn_q;
                            mb_decided <= 1'b1;
                            mb_idx <= f_mb_idx_q;
                            mb_x <= f_mb_x_q;
                            mb_y <= f_mb_y_q;
                            mb_flags <= f_flags_q;
                            // The first column has no left neighbour.
                            if (f_mb_x_q == '0)
                                for (i = 0; i < 4; i = i + 1)
                                    left_modes_q[i] <= 4'hF;
                            if (f_is_p16_q)
                                for (i = 0; i < 16; i = i + 1)
                                    i4_pred_mode_q[i] <= 4'd0;
                            state_q <= ST_ROW_STREAM;
                        end
                    end

                    ST_RECON_NCM_WRITE: begin
                        if (recon_ncm_field_q == 4'd9) begin
                            logic qp_carrier;
                            logic conv_skip;
                            // Advance the decoder's QP only when this macroblock signals a delta.
                            qp_carrier = (!mb_is_inxn_q && !mb_is_p16_q) ||
                                         (cbp_luma_4bits != 4'd0) ||
                                         (cbp_chroma != 2'd0);
                            if (qp_carrier) begin
                                mb_qp_delta_q <= wrapped_mb_qp_delta(
                                    requested_qp_q, qpy_prev_q);
                                qpy_prev_q <= requested_qp_q;
                            end else begin
                                mb_qp_delta_q <= 7'sd0;
                            end
                            // Convert a P16x16 candidate only if it has the inferred skip vector
                            // and no residual. The decoder then infers the same prediction and QP.
                            conv_skip = mb_mv_is_skip_q && mb_is_p16_q &&
                                        (cbp_luma_4bits == 4'd0) &&
                                        (cbp_chroma == 2'd0);
                            mb_conv_skip_q <= conv_skip;
                            recon_mb_done <= 1'b1;
                            state_q <= ST_COMMIT_HANDOFF;
                        end else begin
                            recon_ncm_field_q <= recon_ncm_field_q + 4'd1;
                        end
                    end

                    ST_COMMIT_HANDOFF: begin
                        if (handoff_ready) begin
                            handoff <= 1'b1;
                            if (cur_mb_idx_q ==
                                MB_IDX_W'(W_MBS * H_MBS - 1))
                                state_q <= ST_FRAME_DONE;
                            else
                                state_q <= ST_IDLE;
                        end
                    end

                    ST_FRAME_DONE: begin
                        state_q <= ST_FRAME_DONE;
                    end

                    default: begin
                        state_q <= ST_IDLE;
                    end
                endcase
            end
        end
    end

    // ---- Decision front ----
    // The deblocking filter can admit a macroblock shortly before it has a free slot. I4x4 also
    // needs recon_ready, because luma reconstruction starts early. I16 and P16x16 wait for it at
    // the end of chroma DC processing.
    assign adopt_c = (state_q == ST_IDLE) && front_decided_c && !recon_admit_hold &&
                     (!f_is_inxn_q || recon_ready);
    wire f_last_mb_c = (f_mb_idx_q == MB_IDX_W'(W_MBS * H_MBS - 1));

    // Give the tail priority. A simultaneous front release stays pending.
    wire tail_pred_release_c = inter_pred_done && mb_is_p16_q && rs_run;
    assign pred_release = tail_pred_release_c || f_pred_release_pending_q;
    assign pred_release_slot = tail_pred_release_c ? pred_slot_q : f_pred_slot_q;

    integer fi;
    always_ff @(posedge clk) begin
        if (rst || frame_start) begin
            f_state_q <= frame_start ? F_SRC_WAIT : F_IDLE;
            f_mb_x_q <= '0;
            f_mb_y_q <= '0;
            f_mb_idx_q <= '0;
            f_requested_qp_q <= frame_qp;
            f_mv_is_skip_q <= 1'b0;
            f_is_p16_q <= 1'b0;
            f_mv_x_q <= 16'sd0;
            f_mv_y_q <= 16'sd0;
            f_mvd_x_q <= 16'sd0;
            f_mvd_y_q <= 16'sd0;
            f_slot_q <= 2'd0;
            f_pred_slot_q <= 1'b0;
            f_flags_q <= '0;
            f_top_av_q <= 1'b0;
            f_top_right_av_q <= 1'b0;
            f_left_av_q <= 1'b0;
            f_corner_y_q <= 8'd0;
            f_top_tc_q <= '0;
            f_i16_mode_q <= 2'd0;
            f_chroma_mode_q <= 2'd0;
            f_is_inxn_q <= 1'b0;
            f_tag_q <= 1'b0;
            f_pred_release_pending_q <= 1'b0;
            f_is_cand_q <= 1'b0;
            f_p16_sad_q <= 17'd0;
            f_intra_cost_q <= 18'd0;
            edge_step_q <= 5'd0;
            mb_load_idx_q <= 6'd0;
            preview_load_idx_q <= 7'd0;
            block_idx_q <= 4'd0;
            for (fi = 0; fi < 2; fi = fi + 1)
                f_ncm_top_byte_q[fi] <= 8'd0;
            for (fi = 0; fi < 16; fi = fi + 1) begin
                f_i4_mode_q[fi] <= 4'd0;
                f_top_y_q[fi] <= 8'd0;
            end
            for (fi = 0; fi < 4; fi = fi + 1) f_top_right_y_q[fi] <= 8'd0;
            for (fi = 0; fi < 8; fi = fi + 1) begin
                f_top_cb_q[fi] <= 8'd0;
                f_top_cr_q[fi] <= 8'd0;
            end
        end else begin
            if (f_pred_release_pending_q && !tail_pred_release_c)
                f_pred_release_pending_q <= 1'b0;
            // Preview results arrive in block order. The sixteenth shift puts block zero first.
            if (eval_done) begin
                for (fi = 0; fi < 15; fi = fi + 1)
                    f_i4_mode_q[fi] <= f_i4_mode_q[fi + 1];
                f_i4_mode_q[15] <= eval_best_mode_q;
            end

            unique case (f_state_q)
                F_IDLE: f_state_q <= F_IDLE;

                F_SRC_WAIT: begin
                    if (source_accept_c) begin
                        f_flags_q <= src_flags;
                        f_requested_qp_q <= requested_qp;
                        // Compare with the inferred skip vector before writing the motion context.
                        f_mv_is_skip_q <= source_cand_c &&
                            (mvctx_effective_x == mvctx_skip_x) &&
                            (mvctx_effective_y == mvctx_skip_y);
                        f_is_p16_q <= 1'b0;
                        f_is_cand_q <= source_cand_c;
                        f_p16_sad_q <= src_p16_y_sad;
                        f_mv_x_q <= mvctx_effective_x;
                        f_mv_y_q <= mvctx_effective_y;
                        f_mvd_x_q <= mvctx_mvd_x;
                        f_mvd_y_q <= mvctx_mvd_y;
                        f_slot_q <= src_slot;
                        f_pred_slot_q <= src_pred_slot;
                        if (frame_is_p && !source_cand_c)
                            f_pred_release_pending_q <= 1'b1;
                        f_top_av_q <= !src_flags.slice_start;
                        f_top_right_av_q <= !src_flags.slice_start &&
                                            (int'(f_mb_x_q) + 1 < W_MBS);
                        f_left_av_q <= (f_mb_x_q != '0);
                        // Preserve the corner before refilling the top row.
                        f_corner_y_q <= (!src_flags.slice_start && (f_mb_x_q != '0))
                                        ? f_top_y_q[15] : 8'd0;
                        // Counts stay zero on the first row of a slice.
                        f_top_tc_q <= '0;
                        edge_step_q <= 5'd0;
                        f_state_q <= F_EDGE_ISSUE;
                    end
                end

                // Each step issues an address and captures its word one clock later.
                F_EDGE_ISSUE: f_state_q <= F_EDGE_CAPTURE;

                F_EDGE_CAPTURE: begin
                    unique case (edge_step_q)
                        5'd0, 5'd1, 5'd2, 5'd3: begin
                            for (fi = 0; fi < 4; fi = fi + 1)
                                f_top_y_q[int'({edge_step_q[1:0], 2'b00}) + fi] <=
                                    beat_byte(row_edge_y_rdata, 2'(fi));
                        end
                        5'd4: begin
                            for (fi = 0; fi < 4; fi = fi + 1)
                                f_top_right_y_q[fi] <= beat_byte(row_edge_y_rdata, 2'(fi));
                        end
                        5'd8, 5'd9: begin
                            for (fi = 0; fi < 4; fi = fi + 1)
                                f_top_cb_q[int'({edge_step_q[0], 2'b00}) + fi] <=
                                    beat_byte(row_edge_c_rdata, 2'(fi));
                        end
                        5'd10, 5'd11: begin
                            for (fi = 0; fi < 4; fi = fi + 1)
                                f_top_cr_q[int'({edge_step_q[0], 2'b00}) + fi] <=
                                    beat_byte(row_edge_c_rdata, 2'(fi));
                        end
                        5'd12, 5'd13:
                            f_ncm_top_byte_q[edge_step_q[0]] <= row_ncm_rdata;
                        5'd14, 5'd15, 5'd16, 5'd17,
                        5'd18, 5'd19, 5'd20, 5'd21:
                            if (f_top_av_q)
                                f_top_tc_q[(int'($unsigned(edge_step_q)) - 14) * 5
                                           +: 5] <= row_ncm_rdata[4:0];
                        default: ;
                    endcase

                    if (edge_step_q == 5'(EDGE_STEPS - 1)) begin
                        mb_load_idx_q <= 6'd0;
                        f_state_q <= F_LOAD_MB;
                    end else begin
                        edge_step_q <= edge_step_q + 1'b1;
                        f_state_q <= F_EDGE_ISSUE;
                    end
                end

                F_LOAD_MB: begin
                    if (f_load_fire_c) begin
                        if (mb_load_idx_q == 6'(MB_LOAD_BEATS - 1))
                            f_state_q <= F_MB_START_0;
                        else
                            mb_load_idx_q <= mb_load_idx_q + 1'b1;
                    end
                end

                F_MB_START_0: f_state_q <= F_MB_START_1;

                F_MB_START_1: begin
                    block_idx_q <= 4'd0;
                    preview_load_idx_q <= 7'd0;
                    f_state_q <= F_PREVIEW_LOAD;
                end

                // Load the preview samples between the two-clock macroblock start and block zero.
                F_PREVIEW_LOAD: begin
                    if (f_prev_fire_c) begin
                        if (preview_load_idx_q == 7'(PREVIEW_LOAD_BEATS - 1))
                            f_state_q <= F_BLOCK_START;
                        else
                            preview_load_idx_q <= preview_load_idx_q + 7'd1;
                    end
                end

                // Retry in an available ring window until the evaluator accepts this block.
                F_BLOCK_START: begin
                    if (eval_start_accepted) f_state_q <= F_BLOCK_WAIT;
                end

                // Leave one clock between requests. Results return independently on eval_done.
                F_BLOCK_WAIT: begin
                    if (block_idx_q == 4'd15) begin
                        f_state_q <= F_MB_WAIT;
                    end else begin
                        block_idx_q <= block_idx_q + 1'b1;
                        f_state_q <= F_BLOCK_START;
                    end
                end

                F_MB_WAIT: begin
                    if (eval_mb_eval_done) begin
                        f_i16_mode_q <= eval_i16_best_q;
                        f_chroma_mode_q <= eval_chroma_best_q;
                        f_is_inxn_q <= mb_decision_c;
                        // For candidates this is the smaller of the two weighted intra costs.
                        f_intra_cost_q <= mb_decision_c ? c4_c : c16_c;
                        f_state_q <= f_is_cand_q ? F_COST : F_DECIDED;
                    end
                end

                // Intra releases the predictor. P16x16 keeps the vector.
                F_COST: begin
                    if (f_cost_intra_c) begin
                        f_mv_x_q <= 16'sd0;
                        f_mv_y_q <= 16'sd0;
                        f_mvd_x_q <= 16'sd0;
                        f_mvd_y_q <= 16'sd0;
                        f_pred_release_pending_q <= 1'b1;
                    end else begin
                        f_is_p16_q <= 1'b1;
                        f_is_inxn_q <= 1'b0;
                        f_i16_mode_q <= 2'd0;
                        f_chroma_mode_q <= 2'd0;
                        for (fi = 0; fi < 16; fi = fi + 1)
                            f_i4_mode_q[fi] <= 4'd0;
                    end
                    f_state_q <= F_DECIDED;
                end

                // Keep the entire decision stable until the idle tail takes it.
                F_DECIDED: begin
                    if (adopt_c) begin
                        f_tag_q <= !f_tag_q;
                        if (f_last_mb_c) begin
                            f_state_q <= F_FRAME_DONE;
                        end else begin
                            f_mb_idx_q <= f_mb_idx_q + 1'b1;
                            if (int'(f_mb_x_q) == W_MBS - 1) begin
                                f_mb_x_q <= '0;
                                f_mb_y_q <= f_mb_y_q + 1'b1;
                            end else begin
                                f_mb_x_q <= f_mb_x_q + 1'b1;
                            end
                            f_state_q <= F_SRC_WAIT;
                        end
                    end
                end

                F_FRAME_DONE: f_state_q <= F_FRAME_DONE;

                default: f_state_q <= F_IDLE;
            endcase
        end
    end

`ifndef SYNTHESIS
    // Check access to shared ports, row timing, preview order and candidate decisions.
    always_ff @(posedge clk) begin
        if (!rst && !frame_start) begin
            if (!rs_owner && rs_q_valid)
                $fatal(1, "mb_engine: quantiser request from an idle tail");
            if (!rs_owner && (rs_we || rs_zero || rs_rd))
                $fatal(1, "mb_engine: level port A request from an idle tail");
            if (rs_zero && (rs_we || rs_rd))
                $fatal(1, "mb_engine: luma DC clear overlaps a level memory access");
            if (!rs_owner && (rs_recon_valid || rs_pred_start || rs_claim))
                $fatal(1, "mb_engine: residual path active in an idle tail");
            if (rs_ready && !rs_row_valid)
                $fatal(1, "mb_engine: missing requested prediction beat");
            if (rs_recon_valid && !recon_ready)
                $fatal(1, "mb_engine: reconstruction row while recon_ready low");
        end
    end

    logic [4:0] results_q;
    always_ff @(posedge clk) begin
        if (rst || frame_start || eval_mb_eval_start) begin
            results_q <= 5'd0;
        end else begin
            if (eval_done && (results_q != {1'b0, eval_done_blk}))
                $fatal(1, "mb_engine: result of block %0d in place %0d",
                       eval_done_blk, results_q);
            if (eval_done)
                results_q <= results_q + 5'd1;
            if (eval_mb_eval_done && (results_q != 5'd16))
                $fatal(1, "mb_engine: decision after %0d results", results_q);
        end
    end

    logic cand_inflight_q;
    always_ff @(posedge clk) begin
        if (rst || frame_start) begin
            cand_inflight_q <= 1'b0;
        end else begin
            if (source_accept_c && source_cand_c) begin
                if (!((src_mv_l0_x_qpel >= -16'sd67) && (src_mv_l0_x_qpel <= 16'sd67) &&
                      (src_mv_l0_y_qpel >= -16'sd19) && (src_mv_l0_y_qpel <= 16'sd19)))
                    $fatal(1, "mb_engine: candidate vector outside +/-67 x, +/-19 y in quarter samples");
                if (src_p16_y_sad > 17'd65280)
                    $fatal(1, "mb_engine: candidate luma SAD exceeds 65280");
                cand_inflight_q <= 1'b1;
            end
            if (p_decided) begin
                if (!cand_inflight_q || !f_is_cand_q)
                    $fatal(1, "mb_engine: p_decided without a pending candidate");
                if ((f_mvd_x_q > 16'sd134) || (f_mvd_x_q < -16'sd134) ||
                    (f_mvd_y_q > 16'sd38) || (f_mvd_y_q < -16'sd38))
                    $fatal(1, "mb_engine: candidate MVD outside +/-134 x, +/-38 y in quarter samples");
                if (cost_inter_c[17])
                    $fatal(1, "mb_engine: inter cost exceeds 17 bits");
                cand_inflight_q <= 1'b0;
            end
            if (adopt_c && cand_inflight_q)
                $fatal(1, "mb_engine: tail adopted an undecided candidate");
            if (f_pred_release_pending_q && tail_pred_release_c &&
                ((p_decided && f_cost_intra_c) ||
                 (source_accept_c && frame_is_p && !source_cand_c)))
                $fatal(1, "mb_engine: front lost a pending predictor release");
        end
    end
`endif

`ifndef SYNTHESIS
    // Check raster position, picture class, QP and the 96 rows preceding each completion pulse.
    always_ff @(posedge clk) begin
        if (!rst && mb_decided) begin
            if (!(int'(mb_idx) == int'(mb_y) * W_MBS + int'(mb_x)))
                $fatal(1, "mb_engine: adopted coordinates disagree with mb_idx");
        end
    end

    logic [6:0] recon_contract_beats_q;
    logic       recon_contract_done_q;
    always_ff @(posedge clk) begin
        if (rst || frame_start) begin
            recon_contract_beats_q <= 7'd0;
            recon_contract_done_q <= 1'b0;
        end else begin
            if (adopt_c) begin
                recon_contract_beats_q <= 7'd0;
                recon_contract_done_q <= 1'b0;
            end
            if (source_accept_c && src_candidate && !frame_is_p)
                $fatal(1, "mb_engine: candidate in an I picture");
            if (source_accept_c && ((requested_qp <= 6'd51) !== 1'b1))
                $fatal(1, "mb_engine: QP %0d for a macroblock is not in 0..51", requested_qp);
            if (recon_valid && recon_ready) begin
                if (!(recon_tag < 5'd24))
                    $fatal(1, "mb_engine: invalid reconstructed-pixel tag");
                recon_contract_beats_q <= recon_contract_beats_q + 7'd1;
            end
            if (recon_mb_done) begin
                if (!(recon_contract_beats_q == 7'd96))
                    $fatal(1, "mb_engine: row count at recon_mb_done differs from 96");

                if (recon_contract_done_q)
                    $fatal(1, "mb_engine: duplicate recon_mb_done pulse");
                recon_contract_done_q <= 1'b1;
            end
        end
    end
`endif

`ifndef SYNTHESIS
    // Check the edge steps, conflicts in the row memories and the prefetch of predictions.
    always_ff @(posedge clk) begin
        if (!rst && !frame_start) begin
            if ((f_state_q == F_EDGE_ISSUE) && (edge_step_q >= 5'(EDGE_STEPS)))
                $fatal(1, "mb_engine: edge step %0d", edge_step_q);
            if ((f_state_q == F_EDGE_ISSUE) && row_edge_y_we && (edge_step_q < 5'd8) &&
                (row_edge_y_waddr == row_edge_y_raddr))
                $fatal(1, "mb_engine: simultaneous read and write of the same luma edge word");
            if ((f_state_q == F_EDGE_ISSUE) && row_edge_c_we &&
                (edge_step_q >= 5'd8) && (edge_step_q < 5'd12) &&
                (row_edge_c_waddr == row_edge_c_raddr))
                $fatal(1, "mb_engine: simultaneous read and write of the same chroma edge word");
            if ((f_state_q == F_EDGE_ISSUE) && row_ncm_we &&
                (edge_step_q >= 5'd12) &&
                (row_ncm_waddr == row_ncm_raddr))
                $fatal(1, "mb_engine: simultaneous read and write of the same count or mode byte");
            if (inter_pred_valid && pred_prefetch_next)
                $fatal(1, "mb_engine: predictor replay overlaps prefetch of the next slot");
        end
    end
`endif
endmodule
