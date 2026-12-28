// Copyright 2026 Mark Gajevskis
// SPDX-License-Identifier: Apache-2.0

// Predict P16x16 and skip motion vectors from the neighbours of the next raster macroblock.
// A is the left neighbour, B the one above, C above right and D above left. Read the top row
// two columns ahead so the predictor sees registered neighbours. Use D when C is unavailable.
// With one reference picture, take the sole inter neighbour if there is just one. Otherwise
// take the median of each component separately. On the first row of a slice use A, zero at the left edge.
//
// Present mb_has_top at least one clock before src_accept and through acceptance.
// Pulse src_accept with the source class, vector and column. This advances
// the tracked position. For an intra macroblock assert accept in the same clock to store it.
// For a candidate, store only at the later intra or P16x16 decision, with the candidate's
// column and vector, before accepting the next macroblock.
// Leave at least one clock without src_accept after each source acceptance or store.
// A store updates the left neighbour at the edge and the top memory one clock later.
// The decision predictor registers one clock after its neighbours update. Sample the skip
// vector, effective vector and motion vector difference in the src_accept clock.
//
// The query is combinational and mb_engine registers its answer. With a row above, query
// the tracked position only. Without one, query_mb_x determines whether A is available.
// The preceding search winner takes the place of A, because the core may still have to decide it.
// All vectors use quarter samples. Reset and frame_start restart at the top left.

`default_nettype none

module mv_context_pipe #(
    parameter int W_MBS = 80,
    localparam int MB_X_W = ($clog2(W_MBS) > 1) ? $clog2(W_MBS) : 1
) (
    input  wire                  clk,
    input  wire                  rst,
    input  wire                  frame_start,
    // Position of the query and the searched vector of the macroblock to the left.
    input  wire [MB_X_W-1:0]     query_mb_x,
    input  wire                  query_has_top,
    input  wire signed [7:0]     query_left_mv_x,
    input  wire signed [5:0]     query_left_mv_y,
    output logic signed [15:0]   query_mvp_x, query_mvp_y,

    // The source is available for evaluation even when its coding decision comes later.
    input  wire                  src_accept,
    input  wire                  src_candidate,
    input  wire signed [15:0]    src_mv_x,
    input  wire signed [15:0]    src_mv_y,
    // Store the decision, intra or P16x16 with its vector, at mb_x. Top availability follows the source position.
    input  wire                  accept,
    input  wire [MB_X_W-1:0]     mb_x,
    input  wire                  mb_has_top,
    input  wire                  inter,
    input  wire signed [15:0]    inter_mv_x,
    input  wire signed [15:0]    inter_mv_y,
    // Results for this source on src_accept. The effective vector and the difference are zero
    // for an intra macroblock.
    output logic signed [15:0]   skip_mv_x,
    output logic signed [15:0]   skip_mv_y,
    output logic signed [15:0]   effective_mv_x,
    output logic signed [15:0]   effective_mv_y,
    output logic signed [15:0]   mvd_x,
    output logic signed [15:0]   mvd_y
);
    if (W_MBS < 3) begin : g_width
        $fatal(1, "mv_context_pipe: width must be at least three macroblocks, got %0d", W_MBS);
    end
    localparam logic [MB_X_W-1:0] LAST_COL = MB_X_W'(W_MBS - 1);
    localparam logic [MB_X_W-1:0] PENULT_COL = MB_X_W'(W_MBS - 2);

    // ---- Neighbour entries ----
    // A valid intra neighbour has a zero vector but remains available for the skip rule.
    // The search bounds of +/-67 and +/-19 fit eight and six signed bits respectively.
    typedef struct packed {
        logic              valid;
        logic              inter;
        logic signed [7:0] x;
        logic signed [5:0] y;
    } mv_entry_t;

    // Select the only inter neighbour or the median. Equal median components prefer B, then A.
    localparam logic [1:0] PICK_A = 2'd0;
    localparam logic [1:0] PICK_B = 2'd1;
    localparam logic [1:0] PICK_C = 2'd2;
    localparam logic [1:0] PICK_0 = 2'd3;   // the zero vector

    function automatic logic [1:0] rule_pick_x(
        input logic ai, input logic bi, input logic ci,
        input logic signed [7:0] a, input logic signed [7:0] b, input logic signed [7:0] c
    );
        if (ai && !bi && !ci)
            rule_pick_x = PICK_A;
        else if (!ai && bi && !ci)
            rule_pick_x = PICK_B;
        else if (!ai && !bi && ci)
            rule_pick_x = PICK_C;
        else if (((a <= b) && (b <= c)) || ((c <= b) && (b <= a)))
            rule_pick_x = PICK_B;
        else if (((b <= a) && (a <= c)) || ((c <= a) && (a <= b)))
            rule_pick_x = PICK_A;
        else
            rule_pick_x = PICK_C;
    endfunction

    function automatic logic [1:0] rule_pick_y(
        input logic ai, input logic bi, input logic ci,
        input logic signed [5:0] a, input logic signed [5:0] b, input logic signed [5:0] c
    );
        if (ai && !bi && !ci)
            rule_pick_y = PICK_A;
        else if (!ai && bi && !ci)
            rule_pick_y = PICK_B;
        else if (!ai && !bi && ci)
            rule_pick_y = PICK_C;
        else if (((a <= b) && (b <= c)) || ((c <= b) && (b <= a)))
            rule_pick_y = PICK_B;
        else if (((b <= a) && (a <= c)) || ((c <= a) && (a <= b)))
            rule_pick_y = PICK_A;
        else
            rule_pick_y = PICK_C;
    endfunction

    function automatic logic signed [7:0] pick_x(
        input logic [1:0] p,
        input logic signed [7:0] a, input logic signed [7:0] b, input logic signed [7:0] c
    );
        case (p)
            PICK_A: pick_x = a;
            PICK_B: pick_x = b;
            PICK_C: pick_x = c;
            default: pick_x = 8'sd0;
        endcase
    endfunction

    function automatic logic signed [5:0] pick_y(
        input logic [1:0] p,
        input logic signed [5:0] a, input logic signed [5:0] b, input logic signed [5:0] c
    );
        case (p)
            PICK_A: pick_y = a;
            PICK_B: pick_y = b;
            PICK_C: pick_y = c;
            default: pick_y = 6'sd0;
        endcase
    endfunction

    // C may be absent at the right edge. D is available only away from the left edge.
    function automatic mv_entry_t c_or_d(
        input logic nr, input mv_entry_t c, input logic nz, input mv_entry_t d
    );
        if (nr && c.valid)
            c_or_d = c;
        else if (nz)
            c_or_d = d;
        else
            c_or_d = '0;
    endfunction

    // ---- Top row and raster position ----
    // A clear invalidates the entire top row in one clock.
    wire clear = rst || frame_start;

    // Writes start at column zero and proceed in order. A count that saturates at the picture
    // width masks unwritten columns after a clear without resetting the memory array.
    localparam int TOP_CNT_W = $clog2(W_MBS + 1);
    (* ram_style = "distributed" *) logic [14:0] top_ram [W_MBS];
    logic [TOP_CNT_W-1:0] top_cnt_q;
    mv_entry_t left_q, top_left_q;
    // Queue the last store for the top memory.
    logic              wr_q;
    logic [MB_X_W-1:0] wr_col_q;
    mv_entry_t         wr_entry_q;

    // q_* describes the next source position. The *_acc signals describe its successor.
    logic [MB_X_W-1:0] q_x_q;
    logic              q_nz_q, q_nr_q;
    wire [MB_X_W-1:0]  q_x_acc = (q_x_q == LAST_COL) ? '0 : q_x_q + 1'b1;
    wire               q_nz_acc = (q_x_q != LAST_COL);
    wire               q_nr_acc = (q_x_q == LAST_COL) || (q_x_q != PENULT_COL);

    // The three registers hold B, the potential C and the next top entry in raster order.
    mv_entry_t sb_q, sc_q, sn_q;
    // The decision and search paths can need different top-left entries while a decision is pending.
    mv_entry_t cd_q, lcd_q;
    // Preserve B until a candidate's decision supplies the store.
    mv_entry_t b_hold_q;
    // Register the predictor and skip vector before forming the source results.
    logic signed [7:0] dec_mvp_x_q, dec_skip_x_q;
    logic signed [5:0] dec_mvp_y_q, dec_skip_y_q;

    // Mask every field of an unwritten column.
    function automatic mv_entry_t top_entry(input logic valid, input logic [14:0] stored);
        top_entry = valid ? {1'b1, stored} : '0;
    endfunction
    // Whether column col holds an entry of this picture (see top_cnt_q).
    function automatic logic top_valid(input logic [MB_X_W-1:0] col, input logic [TOP_CNT_W-1:0] cnt);
        top_valid = (TOP_CNT_W'(col) < cnt);
    endfunction

    // Mask B on the first row before saving it as a top-left neighbour.
    mv_entry_t b_cur;
    assign b_cur = mb_has_top ? sb_q : '0;
    // A candidate advances the position without updating the top-left entry.
    mv_entry_t tl_acc;
    assign tl_acc = !src_candidate ? b_cur : top_left_q;

    // An intra macroblock leaves a zero vector.
    mv_entry_t new_entry;
    always_comb begin
        new_entry.valid = 1'b1;
        new_entry.inter = inter;
        new_entry.x = inter ? inter_mv_x[7:0] : 8'sd0;
        new_entry.y = inter ? inter_mv_y[5:0] : 6'sd0;
    end

    // ---- Source position ----
    // Only a source acceptance advances the column. A later decision leaves it in place.
    always_ff @(posedge clk) begin
        if (clear) begin
            q_x_q <= '0;
            q_nz_q <= 1'b0;
            q_nr_q <= 1'b1;
        end else if (src_accept) begin
            q_x_q <= q_x_acc;
            q_nz_q <= q_nz_acc;
            q_nr_q <= q_nr_acc;
        end
    end

    // ---- Top neighbours ----
    // The next two top entries can shift on each source acceptance.
    // The gap before another acceptance lets the memory supply the next lookahead entry.
    // Wrap the read address two columns ahead of the tracked position.
    localparam logic [MB_X_W-1:0] COL2_RESET = MB_X_W'(2);
    logic [MB_X_W-1:0] col2_q;
    always_ff @(posedge clk) begin
        if (clear)
            col2_q <= COL2_RESET;
        else if (src_accept)
            col2_q <= (col2_q == LAST_COL) ? '0 : col2_q + 1'b1;
    end
    always_ff @(posedge clk) begin
        if (clear) begin
            sn_q <= '0;
            sb_q <= '0;
            sc_q <= '0;
            cd_q <= '0;
        end else begin
            // Forward the pending write when the read address wraps onto its column.
            sn_q <= (wr_q && (wr_col_q == col2_q)) ? wr_entry_q
                  : top_entry(top_valid(col2_q, top_cnt_q), top_ram[col2_q]);
            if (src_accept) begin
                sb_q <= sc_q;
                sc_q <= sn_q;
                cd_q <= c_or_d(q_nr_acc, sn_q, q_nz_acc, tl_acc);
            end else if (accept) begin
                // A delayed decision can supply the top-left fallback without advancing the row.
                cd_q <= c_or_d(q_nr_q, sc_q, q_nz_q, b_hold_q);
            end
        end
    end

    // ---- Context stores ----
    // Update A immediately and queue the same entry for the top memory.
    always_ff @(posedge clk) begin
        if (clear) begin
            wr_q <= 1'b0;
            wr_col_q <= '0;
            wr_entry_q <= '0;
            left_q <= '0;
            top_left_q <= '0;
            b_hold_q <= '0;
            top_cnt_q <= '0;
        end else begin
            wr_q <= accept;
            wr_col_q <= mb_x;
            wr_entry_q <= new_entry;
            if (wr_q && (top_cnt_q != TOP_CNT_W'(W_MBS)))
                top_cnt_q <= top_cnt_q + 1'b1;
            if (src_accept)
                b_hold_q <= b_cur;
            if (accept) begin
                // The stored block's B becomes the next block's fallback D.
                top_left_q <= src_accept ? b_cur : b_hold_q;
                left_q <= new_entry;
            end
        end
    end

    // A pending write can land during clear. The cleared count hides it.
    always_ff @(posedge clk) begin
        if (wr_q)
            top_ram[wr_col_q] <= wr_entry_q[14:0];
    end

    // ---- Decision predictor ----
    // Skip uses the predictor unless A or B is unavailable or either is inter with a zero
    // vector. In those cases the skip vector is zero.
    logic a_valid, a_inter, skip_ok;
    logic signed [7:0] a_mv_x;
    logic signed [5:0] a_mv_y;
    logic [1:0] tp_x, tp_y;
    always_comb begin
        a_valid = q_nz_q && left_q.valid;
        a_inter = q_nz_q && left_q.inter;
        a_mv_x = q_nz_q ? left_q.x : 8'sd0;
        a_mv_y = q_nz_q ? left_q.y : 6'sd0;
        tp_x = rule_pick_x(a_inter, sb_q.inter, cd_q.inter, a_mv_x, sb_q.x, cd_q.x);
        tp_y = rule_pick_y(a_inter, sb_q.inter, cd_q.inter, a_mv_y, sb_q.y, cd_q.y);
        skip_ok = a_valid && sb_q.valid &&
                  !(a_inter && (a_mv_x == 8'sd0) && (a_mv_y == 6'sd0)) &&
                  !(sb_q.inter && (sb_q.x == 8'sd0) && (sb_q.y == 6'sd0));
    end

    always_ff @(posedge clk) begin
        if (clear) begin
            dec_mvp_x_q <= 8'sd0;
            dec_mvp_y_q <= 6'sd0;
            dec_skip_x_q <= 8'sd0;
            dec_skip_y_q <= 6'sd0;
        end else begin
            dec_mvp_x_q <= pick_x(mb_has_top ? tp_x : PICK_A, a_mv_x, sb_q.x, cd_q.x);
            dec_mvp_y_q <= pick_y(mb_has_top ? tp_y : PICK_A, a_mv_y, sb_q.y, cd_q.y);
            dec_skip_x_q <= pick_x((mb_has_top && skip_ok) ? tp_x : PICK_0, a_mv_x, sb_q.x, cd_q.x);
            dec_skip_y_q <= pick_y((mb_has_top && skip_ok) ? tp_y : PICK_0, a_mv_y, sb_q.y, cd_q.y);
        end
    end

    // ---- Source results ----
    // Evaluate a candidate as P16x16. Subtraction needs one extra signed bit per component.
    wire signed [7:0] src_qs_x = src_mv_x[7:0];
    wire signed [5:0] src_qs_y = src_mv_y[5:0];
    logic signed [7:0] eff_qs_x;
    logic signed [5:0] eff_qs_y;
    logic signed [8:0] mvd_qs_x;
    logic signed [6:0] mvd_qs_y;
    always_comb begin
        eff_qs_x = 8'sd0;
        eff_qs_y = 6'sd0;
        mvd_qs_x = 9'sd0;
        mvd_qs_y = 7'sd0;
        if (src_candidate) begin
            eff_qs_x = src_qs_x;
            eff_qs_y = src_qs_y;
            mvd_qs_x = 9'(src_qs_x) - 9'(dec_mvp_x_q);
            mvd_qs_y = 7'(src_qs_y) - 7'(dec_mvp_y_q);
        end
        skip_mv_x = {{8{dec_skip_x_q[7]}}, dec_skip_x_q};
        skip_mv_y = {{10{dec_skip_y_q[5]}}, dec_skip_y_q};
        effective_mv_x = {{8{eff_qs_x[7]}}, eff_qs_x};
        effective_mv_y = {{10{eff_qs_y[5]}}, eff_qs_y};
        mvd_x = {{7{mvd_qs_x[8]}}, mvd_qs_x};
        mvd_y = {{9{mvd_qs_y[6]}}, mvd_qs_y};
    end

    // ---- Query ----
    // On the first row only the left edge matters. The search can query column zero
    // before the core restarts its own raster counter.
    wire query_nz = (query_mb_x != '0);
    logic signed [7:0] q_mvp_x;
    logic signed [5:0] q_mvp_y;
    // At the right edge the search needs the preceding row's penultimate entry as D.
    logic d_in_latch_q;
    // Before the penultimate decision, D is in the top row. Once that decision overwrites
    // its column, the top-left register preserves the value from the row above.
    always_ff @(posedge clk) begin
        if (clear)
            d_in_latch_q <= 1'b0;
        else if (accept)
            d_in_latch_q <= (mb_x == PENULT_COL);
    end
    // Keep a separate copy of the penultimate entry so the memory read port can look ahead.
    mv_entry_t top_d_q;
    always_ff @(posedge clk) begin
        if (clear)
            top_d_q <= '0;
        else if (wr_q && (wr_col_q == PENULT_COL))
            top_d_q <= wr_entry_q;
    end
    // Include the write that lands at this edge.
    mv_entry_t top_d;
    assign top_d = (wr_q && (wr_col_q == PENULT_COL)) ? wr_entry_q : top_d_q;
    // Select D for both an immediate store and a later candidate decision.
    wire d_latch_acc = !src_candidate ? (q_x_q == PENULT_COL) : d_in_latch_q;
    mv_entry_t ld_acc, ld_dec;
    assign ld_acc = d_latch_acc ? tl_acc : top_d;
    assign ld_dec = (mb_x == PENULT_COL) ? b_hold_q : top_d;
    always_ff @(posedge clk) begin
        if (clear)
            lcd_q <= '0;
        else if (src_accept)
            lcd_q <= c_or_d(q_nr_acc, sn_q, q_nz_acc, ld_acc);
        else if (accept)
            lcd_q <= c_or_d(q_nr_q, sc_q, q_nz_q, ld_dec);
    end

    // Treat the searched vector as inter wherever there is a left neighbour.
    logic signed [7:0] la_x, qla_x;
    logic signed [5:0] la_y, qla_y;
    logic [1:0] lp_x, lp_y;
    always_comb begin
        la_x = q_nz_q ? query_left_mv_x : 8'sd0;
        la_y = q_nz_q ? query_left_mv_y : 6'sd0;
        lp_x = rule_pick_x(q_nz_q, sb_q.inter, lcd_q.inter, la_x, sb_q.x, lcd_q.x);
        lp_y = rule_pick_y(q_nz_q, sb_q.inter, lcd_q.inter, la_y, sb_q.y, lcd_q.y);
        qla_x = query_has_top ? la_x : (query_nz ? query_left_mv_x : 8'sd0);
        qla_y = query_has_top ? la_y : (query_nz ? query_left_mv_y : 6'sd0);
        q_mvp_x = pick_x(query_has_top ? lp_x : PICK_A, qla_x, sb_q.x, lcd_q.x);
        q_mvp_y = pick_y(query_has_top ? lp_y : PICK_A, qla_y, sb_q.y, lcd_q.y);
    end

    assign query_mvp_x = {{8{q_mvp_x[7]}}, q_mvp_x};
    assign query_mvp_y = {{10{q_mvp_y[5]}}, q_mvp_y};

`ifndef SYNTHESIS
    // Check raster order, acceptance spacing and the column and timing of each store.
    logic chk_top_q;
    always_ff @(posedge clk) chk_top_q <= mb_has_top;
    logic chk_live_q = 1'b0;       // after the first rst or frame_start
    logic chk_busy_q;              // an accept or a store in the clock before
    logic [MB_X_W-1:0] chk_last_x_q;   // column of the last source accept
    logic chk_open_q;              // a candidate without a decision
    always_ff @(posedge clk) begin
        chk_busy_q <= (src_accept || accept) && !(rst || frame_start);
        if (rst || frame_start) begin
            chk_live_q <= 1'b1;
            chk_last_x_q <= '0;
            chk_open_q <= 1'b0;
        end else if (src_accept) begin
            chk_last_x_q <= mb_x;
            chk_open_q <= src_candidate;
        end else if (accept)
            chk_open_q <= 1'b0;
        if (chk_live_q && !(rst || frame_start)) begin
            if (src_accept && ((mb_x != q_x_q) || (mb_has_top !== chk_top_q || mb_has_top !== query_has_top)))
                $fatal(1, "mv_context_pipe: macroblock (%0d, top %0d) accepted, (%0d, top %0d) expected",
                       mb_x, mb_has_top, q_x_q, chk_top_q);
            if (src_accept && chk_busy_q)
                $fatal(1, "mv_context_pipe: macroblock accepted in the clock after an accept or a store");
            if (src_accept && ((accept == src_candidate) || (accept && inter)))
                $fatal(1, "mv_context_pipe: macroblock accepted with candidate %0d, store %0d and inter %0d",
                       src_candidate, accept, inter);
            if (src_accept && chk_open_q)
                $fatal(1, "mv_context_pipe: macroblock accepted before the decision on the candidate");
            if (accept && !src_accept && !chk_open_q)
                $fatal(1, "mv_context_pipe: decision without a candidate");
            if (accept && !src_accept && (mb_x != chk_last_x_q))
                $fatal(1, "mv_context_pipe: decision for column %0d, expected last accepted column %0d",
                       mb_x, chk_last_x_q);
            if (wr_q && (int'(top_cnt_q) < W_MBS) && (int'(wr_col_q) != int'(top_cnt_q)))
                $fatal(1, "mv_context_pipe: vectors stored for column %0d, %0d expected", wr_col_q, top_cnt_q);
        end
    end
`endif
endmodule

`default_nettype wire
