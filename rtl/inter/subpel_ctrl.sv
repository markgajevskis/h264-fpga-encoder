// Copyright 2026 Mark Gajevskis
// SPDX-License-Identifier: Apache-2.0

// Schedule the P16x16 search, reserve a predictor slot and report the winning vector and luma SAD.
// Pulse start with target coordinates while idle, outside frame_start and the following clock.
// If the source is buffered, the first cache request follows start by four clocks. Otherwise
// wait for the copy, then count four clocks from the buffer hit. Copy the next macroblock
// into the other buffer while this search runs.
//
// Schedule relative to the first cache request, with lambda and a free slot available in time
//     2       capture the motion vector predictor
//     3..313  request coarse comparisons and the full zero-vector comparison
//     8       begin accepting lambda
//   323..386  read 16 rows per finalist in rank order
//   397..484  read the region around the whole-sample winner for half-sample refinement
//   508       start the quarter-sample pass at the half-sample winner
//   589       first sample of slot_free
//   590       start the final luma pass and capture the winning vector for chroma
//   591       pulse pred_fill_start and issue the first of 36 chroma requests
//   656       pulse done with the result after 64 luma and 32 chroma words.
// A late lambda can delay selection. A busy slot delays the final pass. Keep the chosen slot
// free and its number stable from acceptance through pred_fill_start.
//
// Registered frame_start or a fault cancels the result. Finish active region and chroma
// requests and the final pass with writes disabled. A fault holds busy until frame_start or
// reset. The caller must ignore completion and reservation pulses in the frame_start clock.
`default_nettype none

module subpel_ctrl #(
    parameter int W_MBS = 80,
    parameter int H_MBS = 45,
    localparam int FINALISTS = 4,
    localparam int MB_X_W = ($clog2(W_MBS) > 1) ? $clog2(W_MBS) : 1,
    localparam int MB_Y_W = ($clog2(H_MBS) > 1) ? $clog2(H_MBS) : 1,
    localparam int TAG_W = 21
) (
    input  wire                      clk,
    input  wire                      rst,
    // The picture boundary cancels outstanding work one clock later.
    input  wire                      frame_start,
    // Start one macroblock. Wait for busy to fall before another start.
    input  wire                      start,
    input  wire [MB_X_W-1:0]         target_mb_x,
    input  wire [MB_Y_W-1:0]         target_mb_y,
    output logic                     busy,
    output logic                     done,
    output logic                     fault,
    // Source slots are consecutive modulo four. Readiness permits a complete luma copy.
    input  wire                      next_bundle_ready,
    input  wire                      src_bundle_ready,
    input  wire [1:0]                src_slot,
    // Enable the cost unit's independent predictor and lambda captures.
    output logic                     mvp_arm,
    output logic                     lambda_arm,
    // Reserve the offered predictor slot before the first write.
    input  wire                      target_slot,
    input  wire                      slot_free,
    output logic                     pred_fill_start,
    // Read the result on done. The narrow copy supplies the next search's left neighbour.
    output logic signed [15:0]       selected_mv_x_qpel,
    output logic signed [15:0]       selected_mv_y_qpel,
    output logic [16:0]              selected_p16_y_sad,
    output logic signed [7:0]        left_searched_mv_x,
    output logic signed [5:0]        left_searched_mv_y,
    // Launch the cache fetch and watch for missing beats.
    output logic                     fetch_clear,
    output logic                     fetch_start,
    output logic [MB_X_W-1:0]        fetch_mb_x,
    output logic [MB_Y_W-1:0]        fetch_mb_y,
    input  wire                      fetch_fault,
    // One tagged window request per clock at most.
    output logic                     win_clear,
    output logic                     win_rd_en,
    output logic [5:0]               win_rd_addr,
    output logic [TAG_W-1:0]         win_rd_tag,
    // Copy from a source slot into one of two buffers and select the SAD array's buffer.
    output logic                     src_clear,
    output logic                     copy_start,
    output logic [1:0]               copy_slot,
    output logic                     copy_buf,
    input  wire                      copy_done,
    input  wire [1:0]                buf_valid,
    output logic                     src_buf,
    // Clear the search pipelines.
    output logic                     sad_clear,
    output logic                     sorter_clear,
    output logic                     cost_mb_start,
    // The sorter holds four signed whole-sample offsets from list_final onward.
    input  wire                      list_final,
    input  wire [FINALISTS*6-1:0]    fin_dx,
    input  wire [FINALISTS*4-1:0]    fin_dy,
    // Cost comparisons return each winner in quarter samples.
    input  wire                      pel_valid,
    input  wire signed [15:0]        pel_mv_x,
    input  wire signed [15:0]        pel_mv_y,
    input  wire                      half_valid,
    input  wire signed [15:0]        half_mv_x,
    input  wire signed [15:0]        half_mv_y,
    input  wire                      final_valid,
    input  wire signed [15:0]        final_mv_x,
    input  wire signed [15:0]        final_mv_y,
    input  wire [16:0]               final_sad,
    // Enable refinement inputs and start each plane read pass with its offset from the whole winner.
    output logic                     hq_en,
    output logic                     pass_start,
    output logic                     pass_final,
    output logic signed [2:0]        pass_x,
    output logic signed [2:0]        pass_y,
    output logic [2:0]               chroma_frac_x,
    output logic [2:0]               chroma_frac_y,
    // Qualify predictor writes by slot reservation and by clock within the final pass.
    input  wire [3:0]                luma_we_raw,
    input  wire [1:0]                chroma_we_raw,
    output logic                     luma_en,
    output logic                     chroma_en,
    output logic                     wr_slot,
    // Suppress cache and SAD commands while the search registers reset.
    output logic                     in_reset
);
    localparam int K = FINALISTS;
    localparam int FE_W = $clog2(K);
    localparam int N_WHOLE = 304;   // 36 batches of eight rows and 16 full rows for zero motion.
    localparam int N_FIN = 16 * K;
    localparam int RG_BEATS = 88;
    // The winner of the quarter-sample pass is known 82 clocks after its start: 69 for the last sums,
    // 4 for their SADs and 9 to compare the costs. slot_free is sampled one clock earlier.
    localparam int SLOT_AT = 81;
    localparam int FC_LAST = 65;                // last luma write
    localparam int FC_DONE = FC_LAST + 1;
    localparam int FC_CHROMA = 0;                // the clock before the first chroma request
    localparam int FC_W = 7;
    localparam int CH_W = 6;

    typedef enum logic [3:0] {
        ST_IDLE    = 4'd0,
        ST_LAUNCH  = 4'd1,     // Wait for the target source buffer.
        ST_WHOLE   = 4'd2,     // Overlap the cache fetch with coarse and zero-vector reads.
        ST_FIN     = 4'd3,     // Read the four finalists once the list is final.
        ST_PEL     = 4'd4,     // Wait for the whole-sample winner.
        ST_HALF    = 4'd5,
        ST_QUARTER = 4'd6,
        ST_SLOT    = 4'd7,     // Wait for a free predictor slot.
        ST_FINAL   = 4'd8,
        ST_DRAIN   = 4'd9,     // Complete active streams after an abort.
        ST_FAULT   = 4'd10
    } state_t;

    (* keep = "true" *) logic rst_q;
    always_ff @(posedge clk) rst_q <= rst;

    logic fs_q;
    always_ff @(posedge clk) begin
        if (rst_q) fs_q <= 1'b0;
        else fs_q <= frame_start;
    end

    // ---- Schedule counters ----
    // Each pass has its own time base so waits between passes do not disturb the read sequence.
    state_t            st_q;
    logic              go_q;
    logic [9:0]        cnt_q;         // Clocks since fetch_start. The first cache request is at 3.
    logic [8:0]        wi_q;          // Next coarse or zero-vector read.
    logic [9:0]        wnext_q;       // its request clock (cnt)
    logic [6:0]        fin_q;         // next finalist read
    logic              rg_act_q;      // region requests 1 .. RG_BEATS-1 running
    logic [6:0]        rg_q;
    logic signed [5:0] px_q;          // Whole winner in whole samples, x in -16..16 and y in -4..4.
    logic signed [3:0] py_q;
    logic [6:0]        pc_q;          // Counts from region start, then restarts for the quarter pass.
    logic              fp_act_q;      // Final pass clocks 1..65.
    logic [FC_W-1:0]   fc_q;          // clocks since the final pass_start
    logic              ch_act_q;      // chroma requests running
    logic [CH_W-1:0]   ch_q;          // {plane, half, row}
    logic signed [7:0] qs_x_q;        // Final vector for chroma addressing and interpolation.
    logic signed [5:0] qs_y_q;
    logic [6:0]        wc_q;          // predictor words written
    logic              fill_q;        // the slot is reserved (fc 1 .. FC_LAST)
    logic              wr_slot_q;
    logic              hq_en_q;
    logic              arm_mvp_q, arm_lam_q;
    logic              drain_fault_q; // DRAIN ends in FAULT
    logic              fault_q;
    logic [1:0]        slot_ready_q;  // A set bit marks a complete 96-word slot.
    logic [FC_W-1:0]   lp_q;          // Zero one clock after pass_start, then counts up to saturation.
    logic [6:0]        lf_q;          // Likewise for the last final pass.

    logic [MB_X_W-1:0] tgt_x_q;
    logic [MB_Y_W-1:0] tgt_y_q;
    logic              cur_buf_q;

    wire mb_active = st_q == ST_WHOLE || st_q == ST_FIN || st_q == ST_PEL || st_q == ST_HALF ||
                     st_q == ST_QUARTER || st_q == ST_SLOT || st_q == ST_FINAL;
    // A picture boundary clears faults as well as cancelling the current macroblock.
    wire abort_c = fs_q || (mb_active && (fetch_fault || fault_q));
    // Suppress commands from the previous state during registered reset.
    wire run = !abort_c && !rst_q;
    wire streams = rg_act_q || ch_act_q || fp_act_q;

    // ---- Source copies ----
    // Record the coordinates when requesting a copy. Accept a hit only when the store
    // confirms the buffer is complete, including the clock of copy_done.
    logic              cp_req_q, cp_busy_q, cp_buf_q;
    logic [1:0]        cp_slot_q;
    logic [1:0]        id_v_q;
    logic [MB_X_W-1:0] id_x_q [2];
    logic [MB_Y_W-1:0] id_y_q [2];
    logic              ahead_done_q;

    logic [1:0] hold_c, hit_in_c, hit_q_c;
    always_comb begin
        for (int b = 0; b < 2; b++) begin
            hold_c[b] = id_v_q[b] && buf_valid[b] && !(cp_busy_q && cp_buf_q == 1'(b) && !copy_done);
            hit_in_c[b] = hold_c[b] && id_x_q[b] == target_mb_x && id_y_q[b] == target_mb_y;
            hit_q_c[b] = hold_c[b] && id_x_q[b] == tgt_x_q && id_y_q[b] == tgt_y_q;
        end
    end

    // Advance in raster order and stop prefetching at the last macroblock.
    wire               row_end = tgt_x_q == MB_X_W'(W_MBS - 1);
    wire               last_mb = row_end && tgt_y_q == MB_Y_W'(H_MBS - 1);
    wire [MB_X_W-1:0]  nxt_x = row_end ? '0 : tgt_x_q + 1'b1;
    wire [MB_Y_W-1:0]  nxt_y = row_end ? tgt_y_q + 1'b1 : tgt_y_q;
    wire ahead_win = (st_q == ST_WHOLE && cnt_q >= 10'd3) || st_q == ST_FIN || st_q == ST_PEL ||
                     st_q == ST_HALF || st_q == ST_QUARTER || st_q == ST_SLOT || st_q == ST_FINAL;
    wire ahead_c = ahead_win && run && next_bundle_ready && !ahead_done_q && !cp_busy_q && !last_mb;
    wire fb_c = st_q == ST_LAUNCH && !fs_q && hit_q_c == 2'b00 && !cp_busy_q && src_bundle_ready;

    always_ff @(posedge clk) begin
        if (rst_q || fs_q) begin
            cp_req_q <= 1'b0;
            cp_busy_q <= 1'b0;
            cp_buf_q <= 1'b0;
            cp_slot_q <= '0;
            id_v_q <= '0;
            for (int b = 0; b < 2; b++) begin
                id_x_q[b] <= '0;
                id_y_q[b] <= '0;
            end
        end else begin
            cp_req_q <= ahead_c || fb_c;
            if (ahead_c || fb_c) begin
                cp_busy_q <= 1'b1;
                cp_buf_q <= !cur_buf_q;
                cp_slot_q <= ahead_c ? src_slot + 2'd1 : src_slot;
                id_v_q[!cur_buf_q] <= 1'b1;
                id_x_q[!cur_buf_q] <= ahead_c ? nxt_x : tgt_x_q;
                id_y_q[!cur_buf_q] <= ahead_c ? nxt_y : tgt_y_q;
            end else if (copy_done) begin
                cp_busy_q <= 1'b0;
            end
        end
    end

    assign copy_start = cp_req_q && !fs_q && !rst_q;
    assign copy_slot = cp_slot_q;
    assign copy_buf = cp_buf_q;
    assign src_buf = cur_buf_q;
    assign src_clear = fs_q;

    // ---- Search launch ----
    // Check the incoming coordinates on start, then the saved coordinates while waiting.
    wire start_ok = start && st_q == ST_IDLE && !fs_q && !frame_start;
    wire go_c = (start_ok && hit_in_c != 2'b00) || (st_q == ST_LAUNCH && !fs_q && hit_q_c != 2'b00);
    wire go_buf_c = start_ok ? hit_in_c[1] : hit_q_c[1];

    // ---- Whole-sample requests ----
    // Fetch supplies the first eight rows two clocks apart. Each request can coincide with
    // the last write it needs. Request every remaining row on consecutive clocks.
    function automatic logic [9:0] whole_cnt(input logic [8:0] i);
        return (i < 9'd8) ? 10'(6 + 2 * int'(i)) : 10'(int'(i) + 13);
    endfunction

    wire whole_req = st_q == ST_WHOLE && cnt_q == wnext_q && run;
    wire fin_req = st_q == ST_FIN && list_final && run;
    wire rg_start_c = st_q == ST_PEL && pel_valid && run;
    // Let active streams finish after an abort unless reset intervenes.
    wire rg_req = rg_start_c || (rg_act_q && !rst_q);
    wire ch_req = ch_act_q && !rst_q;

    logic [5:0] w_addr, w_shift, w_index;
    logic [3:0] w_row;
    logic       w_full;
    always_comb begin
        logic [5:0] b;
        b = wi_q[8:3];
        if (wi_q < 9'd288) begin
            // Four batches per vertical offset. Row k compares source row 2*k with row dy+2*k.
            // Byte 32 is horizontal offset zero. All shifts are measured from byte 13.
            w_addr = 6'(3 + int'(b[5:2]) + 2 * int'(wi_q[2:0]));
            w_shift = {1'b0, b[1:0], 3'd3};
            w_row = {1'b0, wi_q[2:0]};
            w_index = b;
            w_full = 1'b0;
        end else begin
            // Read all 16 rows at the zero vector while the sorter finishes.
            w_addr = 6'(7 + int'(wi_q[3:0]));
            w_shift = 6'd19;
            w_row = wi_q[3:0];
            w_index = 6'd0;
            w_full = 1'b1;
        end
    end

    // The high bits select the finalist, the low four select the row within its block.
    logic signed [5:0] fdx [K];
    logic signed [3:0] fdy [K];
    for (genvar e = 0; e < K; e++) begin : g_fin
        assign fdx[e] = fin_dx[6*e +: 6];
        assign fdy[e] = fin_dy[4*e +: 4];
    end

    logic [5:0]      f_addr, f_shift;
    logic [FE_W-1:0] f_e;
    always_comb begin
        logic signed [5:0] dx;
        logic signed [3:0] dy;
        f_e = fin_q[4 +: FE_W];
        dx = fdx[f_e];
        dy = fdy[f_e];
        f_addr = 6'(7 + int'(dy) + int'(fin_q[3:0]));
        f_shift = 6'd19 + $unsigned(dx);
    end

    // ---- Refinement region ----
    // Read 22 rows starting three rows above the winner. For phase p the five horizontal
    // filters use ten bytes starting at window byte 29 + px + 4*p.
    logic signed [5:0] rpx;
    logic signed [3:0] rpy;
    logic [6:0]        r_idx;
    logic [5:0]        r_addr, r_shift;
    logic [4:0]        r_row;
    always_comb begin
        rpx = rg_start_c ? 6'(pel_mv_x >>> 2) : px_q;
        rpy = rg_start_c ? 4'(pel_mv_y >>> 2) : py_q;
        r_idx = rg_start_c ? 7'd0 : rg_q;
        r_row = r_idx[6:2];
        r_addr = {{2{rpy[3]}}, rpy} + 6'd4 + {1'b0, r_row};
        r_shift = $unsigned(rpx) + {2'b01, r_idx[1:0], 2'b00};
    end

    // ---- Chroma requests ----
    // Divide the final vector by eight with rounding toward negative infinity. An odd macroblock
    // column starts eight bytes into a beat and the right half starts four samples further on.
    logic signed [7:0] cqx;
    logic signed [5:0] cqy;
    logic              c_pl, c_half;
    logic [3:0]        c_k;
    logic [5:0]        c_addr, c_shift;
    always_comb begin
        logic [6:0] s;
        cqx = qs_x_q;
        cqy = qs_y_q;
        {c_pl, c_half} = ch_q[CH_W-1 -: 2];
        c_k = ch_q[3:0];
        c_addr = 6'((c_pl ? 51 : 35) + (int'(cqy) >>> 3) + int'(c_k));
        s = 7'(32 + 8 * int'(tgt_x_q[0]) + 4 * int'(c_half) + (int'(cqx) >>> 3));
        c_shift = 6'(s - 7'd13);
    end

    // ---- Window arbitration ----
    // Bits 20..18 select chroma, region or whole. Bits 5..0 always carry the shift.
    // The middle bits carry plane, half and row for chroma, phase and row for the filters,
    // or the full comparison flag, row and index for the SAD array.
    always_comb begin
        win_rd_en = 1'b0;
        win_rd_addr = '0;
        win_rd_tag = '0;
        if (whole_req) begin
            win_rd_en = 1'b1;
            win_rd_addr = w_addr;
            win_rd_tag = {3'b001, w_full, 1'b0, w_row, w_index, w_shift};
        end else if (fin_req) begin
            win_rd_en = 1'b1;
            win_rd_addr = f_addr;
            win_rd_tag = {3'b001, 1'b1, 1'b0, fin_q[3:0], 2'b00, 4'(int'(f_e) + 1), f_shift};
        end else if (rg_req) begin
            win_rd_en = 1'b1;
            win_rd_addr = r_addr;
            win_rd_tag = {3'b010, r_idx[0], r_row, 5'd0, r_idx[1], r_shift};
        end else if (ch_req) begin
            win_rd_en = 1'b1;
            win_rd_addr = c_addr;
            win_rd_tag = {3'b100, c_pl, c_half, c_k, 6'd0, c_shift};
        end
    end

    // ---- Plane passes ----
    // Start the quarter pass on the half result and the final pass after slot acceptance.
    wire qp_start_c = st_q == ST_HALF && half_valid && run;
    wire fp_start_c = st_q == ST_FINAL && fc_q == '0 && run;
    assign pass_start = qp_start_c || fp_start_c;
    assign pass_final = st_q == ST_FINAL;
    // Subtract the whole winner modulo eight. Its low two bits are zero, so only bit 2 can flip.
    always_comb begin
        pass_x = '0;
        pass_y = '0;
        pass_x[1:0] = pass_final ? final_mv_x[1:0] : half_mv_x[1:0];
        pass_y[1:0] = pass_final ? final_mv_y[1:0] : half_mv_y[1:0];
        pass_x[2] = (pass_final ? final_mv_x[2] : half_mv_x[2]) ^ pel_mv_x[2];
        pass_y[2] = (pass_final ? final_mv_y[2] : half_mv_y[2]) ^ pel_mv_y[2];
    end
    assign chroma_frac_x = qs_x_q[2:0];
    assign chroma_frac_y = qs_y_q[2:0];
    assign hq_en = hq_en_q && run;

    // ---- Predictor writes ----
    // Count from the final pass start. Luma writes one word per clock from 2 through 65.
    // Chroma takes four clocks through the window and rotator and two through interpolation.
    // The first row of each half supplies history, leaving four runs of eight writes.
    logic luma_win, chroma_win;
    always_comb begin
        luma_win = fc_q >= FC_W'(2) && fc_q <= FC_W'(FC_LAST);
        chroma_win = fc_q >= FC_W'(8) && fc_q <= FC_W'(42) &&
                     fc_q != FC_W'(16) && fc_q != FC_W'(25) && fc_q != FC_W'(34);
        if (st_q != ST_FINAL) begin
            luma_win = 1'b0;
            chroma_win = 1'b0;
        end
    end
    wire luma_ok = luma_win && fill_q;
    wire chroma_ok = chroma_win && fill_q;
    assign luma_en = luma_ok && run;
    assign chroma_en = chroma_ok && run;
    assign wr_slot = wr_slot_q;
    assign pred_fill_start = st_q == ST_FINAL && fc_q == FC_W'(1) && run;
    assign in_reset = rst_q;

    wire [3:0] luma_we_g = luma_we_raw & {4{luma_en}};
    wire [1:0] chroma_we_g = chroma_we_raw & {2{chroma_en}};
    wire [6:0] words_c = 7'(|luma_we_g) + 7'(|chroma_we_g);
    wire [6:0] wc_next = wc_q + words_c;
    wire write_bad = ((luma_we_raw != 4'd0 && !luma_ok) || (chroma_we_raw != 2'd0 && !chroma_ok)) &&
                     st_q != ST_DRAIN && run;
    // Require both the completion mark and the exact word count before reporting done.
    wire done_due = st_q == ST_FINAL && fc_q == FC_W'(FC_DONE) && run;
    wire slot_whole = slot_ready_q[wr_slot_q] && wc_q == 7'd96;
    assign done = done_due && slot_whole;
    wire done_short = done_due && !slot_whole;

    // ---- Main sequence ----
    // Advance the streaming counters independently of the state that accepts their results.
    always_ff @(posedge clk) begin
        if (rst_q) begin
            st_q <= ST_IDLE;
            go_q <= 1'b0;
            cnt_q <= '0;
            wi_q <= '0;
            wnext_q <= '0;
            fin_q <= '0;
            rg_act_q <= 1'b0;
            rg_q <= '0;
            px_q <= '0;
            py_q <= '0;
            pc_q <= '0;
            fp_act_q <= 1'b0;
            fc_q <= '0;
            ch_act_q <= 1'b0;
            ch_q <= '0;
            qs_x_q <= '0;
            qs_y_q <= '0;
            wc_q <= '0;
            fill_q <= 1'b0;
            wr_slot_q <= 1'b0;
            hq_en_q <= 1'b0;
            arm_mvp_q <= 1'b0;
            arm_lam_q <= 1'b0;
            drain_fault_q <= 1'b0;
            fault_q <= 1'b0;
            slot_ready_q <= '0;
            lp_q <= '1;
            lf_q <= '1;
            tgt_x_q <= '0;
            tgt_y_q <= '0;
            cur_buf_q <= 1'b0;
            ahead_done_q <= 1'b0;
        end else begin
            go_q <= go_c;
            if (cnt_q != '1) cnt_q <= cnt_q + 10'd1;
            if (pc_q != '1) pc_q <= pc_q + 7'd1;
            if (lp_q != '1) lp_q <= lp_q + 1'b1;
            if (lf_q != '1) lf_q <= lf_q + 7'd1;
            if (pass_start) lp_q <= '0;
            if (fp_start_c) lf_q <= '0;

            // Complete each stream once started, including during drain.
            if (rg_start_c) begin
                rg_act_q <= 1'b1;
                rg_q <= 7'd1;
                px_q <= rpx;
                py_q <= rpy;
            end else if (rg_act_q) begin
                rg_q <= rg_q + 7'd1;
                if (rg_q == 7'(RG_BEATS - 1)) rg_act_q <= 1'b0;
            end
            if (fp_start_c) fp_act_q <= 1'b1;
            if (fp_act_q || fp_start_c) fc_q <= fc_q + 1'b1;
            if (fp_act_q && fc_q == FC_W'(FC_LAST)) fp_act_q <= 1'b0;
            if (st_q == ST_FINAL && fc_q == FC_W'(FC_CHROMA) && run) begin
                ch_act_q <= 1'b1;
                ch_q <= '0;
            end else if (ch_act_q) begin
                ch_q <= ch_q + 1'b1;
                if (ch_q[3]) ch_q <= CH_W'({ch_q[CH_W-1 -: 2] + 2'd1, 4'd0});
                if (ch_q == CH_W'(56)) ch_act_q <= 1'b0;     // 56 = {3, row 8}
            end
            if (fp_start_c) begin
                qs_x_q <= 8'(final_mv_x);
                qs_y_q <= 6'(final_mv_y);
            end

            wc_q <= wc_next;
            if (write_bad || done_short) fault_q <= 1'b1;

            if (pred_fill_start) slot_ready_q[wr_slot_q] <= 1'b0;
            if (wc_q != 7'd96 && wc_next == 7'd96) slot_ready_q[wr_slot_q] <= 1'b1;

            if (whole_req) begin
                wi_q <= wi_q + 9'd1;
                wnext_q <= whole_cnt(wi_q + 9'd1);
            end
            if (fin_req) fin_q <= fin_q + 7'd1;
            if (st_q == ST_WHOLE && cnt_q == 10'd4) arm_mvp_q <= 1'b1;
            if (st_q == ST_WHOLE && cnt_q == 10'd10) arm_lam_q <= 1'b1;
            if (ahead_c) ahead_done_q <= 1'b1;

            if (abort_c) begin
                // A picture boundary allows a return to idle. Other aborts leave a persistent fault.
                hq_en_q <= 1'b0;
                fill_q <= 1'b0;
                arm_mvp_q <= 1'b0;
                arm_lam_q <= 1'b0;
                if (fs_q) begin
                    fault_q <= 1'b0;
                    drain_fault_q <= 1'b0;
                end else begin
                    fault_q <= 1'b1;
                    drain_fault_q <= 1'b1;
                end
                if (mb_active || st_q == ST_DRAIN)
                    st_q <= streams ? ST_DRAIN : (fs_q ? ST_IDLE : ST_FAULT);
                else if (st_q == ST_LAUNCH || st_q == ST_FAULT)
                    st_q <= ST_IDLE;
            end else begin
                unique case (st_q)
                    ST_IDLE: begin
                        if (start_ok) begin
                            tgt_x_q <= target_mb_x;
                            tgt_y_q <= target_mb_y;
                            st_q <= go_c ? ST_WHOLE : ST_LAUNCH;
                        end
                    end
                    ST_LAUNCH: if (go_c) st_q <= ST_WHOLE;
                    ST_WHOLE: begin
                        if (whole_req && int'(wi_q) == N_WHOLE - 1)
                            st_q <= ST_FIN;
                    end
                    ST_FIN: if (fin_req && int'(fin_q) == N_FIN - 1) st_q <= ST_PEL;
                    ST_PEL: begin
                        if (rg_start_c) begin
                            st_q <= ST_HALF;
                            pc_q <= 7'd1;
                            hq_en_q <= 1'b1;
                        end
                    end
                    ST_HALF: begin
                        if (qp_start_c) begin
                            st_q <= ST_QUARTER;
                            pc_q <= 7'd1;
                        end
                    end
                    ST_QUARTER: if (pc_q == 7'(SLOT_AT - 1)) st_q <= ST_SLOT;
                    ST_SLOT: begin
                        if (slot_free) begin
                            st_q <= ST_FINAL;
                            fc_q <= '0;
                            wr_slot_q <= target_slot;
                        end
                    end
                    ST_FINAL: begin
                        if (fc_q == '0) begin
                            fill_q <= 1'b1;
                            hq_en_q <= 1'b0;
                        end
                        if (fc_q == FC_W'(FC_LAST)) fill_q <= 1'b0;
                        if (fc_q == FC_W'(FC_DONE)) begin
                            st_q <= done_short ? ST_FAULT : ST_IDLE;
                            arm_mvp_q <= 1'b0;
                            arm_lam_q <= 1'b0;
                        end
                    end
                    ST_DRAIN: if (!streams) st_q <= drain_fault_q ? ST_FAULT : ST_IDLE;
                    ST_FAULT: ;
                    default: st_q <= ST_IDLE;
                endcase
            end

            if (go_c && !abort_c) begin
                // The fetch starts next clock with a complete source buffer selected.
                cur_buf_q <= go_buf_c;
                cnt_q <= '0;
                wi_q <= '0;
                wnext_q <= whole_cnt(9'd0);
                fin_q <= '0;
                wc_q <= '0;
                ahead_done_q <= 1'b0;
                arm_mvp_q <= 1'b0;
                arm_lam_q <= 1'b0;
            end
            if (fs_q) slot_ready_q <= '0;
        end
    end

    // Keep busy high through local reset and the registered picture boundary.
    assign busy = st_q != ST_IDLE || rst_q || fs_q;
    assign fault = fault_q && !rst_q && !fs_q;
    assign mvp_arm = arm_mvp_q;
    assign lambda_arm = arm_lam_q;

    // ---- Fetch and pipeline clears ----
    // A search clears the window and arithmetic state. A picture boundary also cancels the fetch.
    assign fetch_start = go_q && !fs_q && !rst_q;
    assign fetch_mb_x = tgt_x_q;
    assign fetch_mb_y = tgt_y_q;
    assign fetch_clear = fs_q;
    // The last region request spends another clock in the window address register.
    // Let it reach the memory even if an abort coincides with that clock.
    logic rg_pending_q;
    always_ff @(posedge clk) rg_pending_q <= !rst_q && rg_req;
    assign win_clear = go_q || (abort_c && !streams && !rg_start_c && !rg_pending_q);
    assign sad_clear = go_q || abort_c;
    assign sorter_clear = go_q || abort_c;
    assign cost_mb_start = go_q || abort_c;

    // ---- Search result ----
    // Register the winner on the last luma write so it accompanies done.
    always_ff @(posedge clk) begin
        if (rst_q || fs_q) begin
            selected_mv_x_qpel <= '0;
            selected_mv_y_qpel <= '0;
            selected_p16_y_sad <= '0;
            left_searched_mv_x <= '0;
            left_searched_mv_y <= '0;
        end else if (st_q == ST_FINAL && fc_q == FC_W'(FC_DONE - 1) && run) begin
            selected_mv_x_qpel <= final_mv_x;
            selected_mv_y_qpel <= final_mv_y;
            selected_p16_y_sad <= final_sad;
            left_searched_mv_x <= 8'(final_mv_x);
            left_searched_mv_y <= 6'(final_mv_y);
        end
    end

`ifndef SYNTHESIS
    // ---- Checks ----
    // Check launch, source validity, stream timing, slot reservation and result counts.
    // The quarter-sample pass reads the filter memories in the 68 clocks after its start, the final
    // pass in 64. A region request may come 61 clocks after the start of the final pass, because its
    // first beat reaches the filters four clocks later. lf_q counts from the clock after that start.
    localparam int PASS_GAP = 69;
    localparam int REGION_GAP = 60;

    always_ff @(posedge clk) begin
        if (!rst && rst_q && start)
            $fatal(1, "subpel_ctrl: start during registered reset");
        if (!rst && !rst_q) begin
            if (start && st_q != ST_IDLE)
                $fatal(1, "subpel_ctrl: start while busy (state %0d)", st_q);
            if (start && st_q == ST_IDLE && (frame_start || fs_q))
                $fatal(1, "subpel_ctrl: start during frame_start or the following clock");
            if (write_bad)
                $fatal(1, "subpel_ctrl: unscheduled write (luma %b, chroma %b, state %0d, clock %0d, reserved %b)",
                       luma_we_raw, chroma_we_raw, st_q, fc_q, fill_q);
            if (done_short)
                $fatal(1, "subpel_ctrl: incomplete predictor at completion (%0d words, slot mark %b)",
                       wc_q, slot_ready_q[wr_slot_q]);
            if ((mb_active && st_q != ST_WHOLE || st_q == ST_WHOLE && cnt_q >= 10'd3) && run &&
                !buf_valid[cur_buf_q])
                $fatal(1, "subpel_ctrl: source store of the macroblock not valid during its search");
            if (copy_start && mb_active && cp_buf_q == cur_buf_q)
                $fatal(1, "subpel_ctrl: copy into the store of the macroblock being searched");
            if (rg_start_c && lf_q < 7'(REGION_GAP))
                $fatal(1, "subpel_ctrl: region too early (delay counter %0d, minimum %0d)",
                       lf_q, REGION_GAP);
            if (pass_start && lp_q < FC_W'(PASS_GAP - 1))
                $fatal(1, "subpel_ctrl: passes only %0d clocks apart (minimum %0d)",
                       lp_q + 1'b1, PASS_GAP);
            if (pass_start && (pel_mv_x[1:0] != 2'b00 || pel_mv_y[1:0] != 2'b00))
                $fatal(1, "subpel_ctrl: whole winner (%0d, %0d) has a fractional part", pel_mv_x, pel_mv_y);
            if (st_q == ST_FINAL && fc_q <= FC_W'(1) && run && target_slot != wr_slot_q)
                $fatal(1, "subpel_ctrl: wrong slot before reservation at final pass clock %0d", fc_q);
            if (st_q == ST_FINAL && fc_q <= FC_W'(1) && run && !slot_free)
                $fatal(1, "subpel_ctrl: slot unavailable before reservation at final pass clock %0d", fc_q);
            if (qp_start_c && rg_act_q)
                $fatal(1, "subpel_ctrl: quarter pass_start during the region stream");
            if (st_q == ST_FINAL && fc_q == '0 && run && !final_valid)
                $fatal(1, "subpel_ctrl: winning vector unavailable at final pass start");
            if (pel_valid && (st_q == ST_WHOLE && cnt_q != 10'd0 || st_q == ST_FIN))
                $fatal(1, "subpel_ctrl: whole winner valid before the last whole-sample read");
            if (int'(whole_req) + int'(fin_req) + int'(rg_req) + int'(ch_req) > 1)
                $fatal(1, "subpel_ctrl: two window reads in one clock");
        end
    end
`endif
endmodule

`default_nettype wire
