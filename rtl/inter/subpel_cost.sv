// Copyright 2026 Mark Gajevskis
// SPDX-License-Identifier: Apache-2.0

// Select the motion vector with the lowest luma SAD plus lambda times the estimated vector bits.
// Compare zero first, then the four finalists in rank order. Refine the winner by half a sample,
// then the next winner by a quarter sample. Each step compares the centre before its eight
// neighbours in raster order. Ties keep the earlier vector.
//
// Pulse mb_start with limit_mv to restrict winners to the rows above the refresh band.
// The pulse clears captures and results. In subsequent clocks the first mvp_arm
// captures the predictor and the first lambda_arm with lambda_valid captures lambda.
// Hold the finalist list from list_final through the whole-sample selection. Send full SADs
// in order, then one set of eight SADs per step after the preceding winner is valid.
// SADs can arrive before their bit costs. The scans wait for both, with no input backpressure.
//
// The whole-sample winner is valid two clocks after the last full SAD enters the cost adder.
// Each refinement winner is valid nine clocks after its SADs and all eight terms are available.
// Each result holds until mb_start or registered reset. All output vectors use quarter samples.

`default_nettype none

module subpel_cost #(
    localparam int FINALISTS = 4
) (
    input  wire                      clk,
    input  wire                      rst,
    // Predictor bounds are +/-67 horizontally and +/-19 vertically in quarter samples.
    input  wire                      mb_start,
    input  wire                      limit_mv,
    input  wire                      mvp_arm,
    input  wire signed [15:0]        mvp_x,
    input  wire signed [15:0]        mvp_y,
    // Capture the macroblock's bit weight independently of the predictor.
    input  wire                      lambda_arm,
    input  wire                      lambda_valid,
    input  wire [6:0]                mb_lambda,
    // Signed whole-sample offsets, best finalist in the low bits.
    input  wire                      list_final,
    input  wire [FINALISTS*6-1:0]    list_dx,
    input  wire [FINALISTS*4-1:0]    list_dy,
    // Index 0 denotes zero motion, indices 1..4 the finalists.
    input  wire                      full_valid,
    input  wire [3:0]                full_index,
    input  wire [16:0]               full_sad,
    // Half (0) or quarter (1) SADs, 17 bits each with the upper left first.
    input  wire                      ref_valid,
    input  wire                      ref_stage,
    input  wire [135:0]              ref_sads,
    // Successive winners. final_sad excludes the bit cost.
    output logic                     pel_valid,
    output logic signed [15:0]       pel_mv_x,
    output logic signed [15:0]       pel_mv_y,
    output logic                     half_valid,
    output logic signed [15:0]       half_mv_x,
    output logic signed [15:0]       half_mv_y,
    output logic                     final_valid,
    output logic signed [15:0]       final_mv_x,
    output logic signed [15:0]       final_mv_y,
    output logic [16:0]              final_sad
);
    logic captured;
    logic [16:0] pel_cost;
    logic [16:0] pel_sad;
    logic [16:0] half_cost;
    logic [16:0] half_sad;
    logic wcost_valid;
    logic [3:0] wcost_index;
    logic [16:0] wcost;
    localparam int K = FINALISTS;
    localparam int NW = K + 1;     // Include zero alongside the four finalists.
    localparam int NT = NW + 16;               // terms per macroblock
    localparam int MVD_Y_W = 7;

    (* keep = "true" *) logic rst_q;
    always_ff @(posedge clk) rst_q <= rst;

    // ---- Vector bit estimate ----
    // For signed Exp-Golomb coding, code number plus one is 2*v if positive, 1-2*v otherwise.
    // The highest set bit gives the prefix length. The code has twice that length plus one bit.
    // Differences can reach +/-134 horizontally and +/-38 vertically, hence nine and seven bits.
    function automatic logic [4:0] len_se9(input logic signed [8:0] v);
        logic signed [10:0] twice;
        logic [9:0] k1;
        logic [3:0] msb;
        begin
            twice = {{2{v[8]}}, v} <<< 1;
            k1 = (v > 9'sd0) ? twice[9:0] : 10'(11'sd1 - twice);
            msb = 4'd0;
            for (int b = 1; b < 10; b++) if (k1[b]) msb = 4'(b);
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
            for (int b = 1; b < 8; b++) if (k1[b]) msb = 3'(b);
            len_se7 = {msb, 1'b1};
        end
    endfunction

    // Neighbours run left to right, top to bottom, skipping the centre.
    function automatic logic signed [1:0] ord_x(input int g);
        return (g == 0 || g == 3 || g == 5) ? -2'sd1 : (g == 1 || g == 6) ? 2'sd0 : 2'sd1;
    endfunction
    function automatic logic signed [1:0] ord_y(input int g);
        return (g < 3) ? -2'sd1 : (g < 5) ? 2'sd0 : 2'sd1;
    endfunction

    // ---- Macroblock inputs ----
    // Both captures must complete before the first term can issue.
    logic limit_q;
    always_ff @(posedge clk)
        if (mb_start) limit_q <= limit_mv;

    logic              mvp_cap_q, lam_cap_q;
    logic signed [7:0] mvp_x_q;
    logic signed [5:0] mvp_y_q;
    logic [6:0]        lam_q;

    assign captured = mvp_cap_q && lam_cap_q;

    always_ff @(posedge clk) begin
        if (rst_q || mb_start) begin
            mvp_cap_q <= 1'b0;
            lam_cap_q <= 1'b0;
            mvp_x_q <= '0;
            mvp_y_q <= '0;
            lam_q <= '0;
        end else begin
            if (mvp_arm && !mvp_cap_q) begin
                mvp_cap_q <= 1'b1;
                mvp_x_q <= 8'(mvp_x);
                mvp_y_q <= 6'(mvp_y);
            end
            if (lambda_arm && lambda_valid && !lam_cap_q) begin
                lam_cap_q <= 1'b1;
                lam_q <= mb_lambda;
            end
        end
    end

    // ---- Candidate vectors ----
    // Convert whole offsets to quarter samples before subtracting the predictor.
    logic signed [7:0] p_x_q, h_x_q;      // Whole and half winners.
    logic signed [5:0] p_y_q, h_y_q;

    function automatic logic signed [7:0] whole_x(input int w, input logic [FINALISTS*6-1:0] dx);
        if (w == 0) return 8'sd0;
        return 8'(4 * int'($signed(dx[6*(w-1) +: 6])));
    endfunction
    function automatic logic signed [5:0] whole_y(input int w, input logic [FINALISTS*4-1:0] dy);
        if (w == 0) return 6'sd0;
        return 6'(4 * int'($signed(dy[4*(w-1) +: 4])));
    endfunction

    // ---- Bit cost pipeline ----
    // Issue one vector per clock when its centre is known. Three registers separate the
    // vector difference, total code length and multiplication by lambda.
    logic [4:0]  tn_q;            // Five whole, eight half and eight quarter terms, in that order.
    logic        tn_ok;
    logic signed [7:0] tv_x;
    logic signed [5:0] tv_y;

    always_comb begin
        int t;
        t = int'(tn_q);
        tv_x = '0;
        tv_y = '0;
        if (t < NW) begin
            tn_ok = captured && (t == 0 || list_final);
            tv_x = whole_x(t, list_dx);
            tv_y = whole_y(t, list_dy);
        end else if (t < NW + 8) begin
            tn_ok = pel_valid;
            tv_x = p_x_q + 8'(2 * int'(ord_x(t - NW)));
            tv_y = p_y_q + 6'(2 * int'(ord_y(t - NW)));
        end else if (t < NW + 16) begin
            tn_ok = half_valid;
            tv_x = h_x_q + 8'(ord_x(t - NW - 8));
            tv_y = h_y_q + 6'(ord_y(t - NW - 8));
        end else begin
            tn_ok = 1'b0;
        end
    end

    // Carry eligibility beside the bit cost. Whole vertical offsets may reach zero.
    // Fractional offsets need room for three extra lines of the interpolation filter.
    logic t1_allowed, t2_allowed, t3_allowed;
    always_ff @(posedge clk) begin
        t1_allowed <= !limit_q || tv_y < -6'sd8 || (tv_y <= 0 && tv_y[1:0] == 0);
        t2_allowed <= t1_allowed;
        t3_allowed <= t2_allowed;
    end

    logic                      t1_v, t2_v, t3_v;
    logic [4:0]                t1_dst, t2_dst, t3_dst;
    logic signed [8:0]         t1_mvd_x;
    logic signed [MVD_Y_W-1:0] t1_mvd_y;
    logic [4:0]                t2_bits;
    (* use_dsp = "no" *) logic [11:0] t3_term;

    always_ff @(posedge clk) begin
        if (rst_q || mb_start) begin
            tn_q <= '0;
            {t1_v, t2_v, t3_v} <= '0;
            {t1_dst, t2_dst, t3_dst} <= '0;
            t1_mvd_x <= '0;
            t1_mvd_y <= '0;
            t2_bits <= '0;
            t3_term <= '0;
        end else begin
            t1_v <= tn_ok;
            t1_dst <= tn_q;
            t1_mvd_x <= 9'(tv_x) - 9'(mvp_x_q);
            t1_mvd_y <= MVD_Y_W'(7'(tv_y) - 7'(mvp_y_q));
            if (tn_ok) tn_q <= tn_q + 5'd1;
            t2_v <= t1_v;
            t2_dst <= t1_dst;
            t2_bits <= 5'(len_se9(t1_mvd_x)) + 5'(len_se7(7'(t1_mvd_y)));
            t3_v <= t2_v;
            t3_dst <= t2_dst;
            t3_term <= 12'(lam_q) * 12'(t2_bits);
        end
    end

    // Each scan finishes before the next issues terms. Reuse locations 0..4 for whole vectors
    // and 0..7 for each refinement. Valid bits protect against reading a preceding scan's terms.
    (* ram_style = "distributed" *) logic [12:0] term_mem [16];
    logic [8:0]  wterm_v;
    logic [7:0]  rterm_v;
    // Subtract modulo eight with an unsigned index so positions 4..7 remain positive.
    localparam logic [2:0] NW3 = 3'(unsigned'(NW));
    wire [2:0]   r_dst = t3_dst[2:0] - NW3;
    wire         whole_term = int'(t3_dst) < NW;
    wire [3:0]   term_wr = whole_term ? t3_dst[3:0] : {1'b0, r_dst};
    always_ff @(posedge clk)
        if (t3_v && !rst_q && !mb_start) term_mem[term_wr] <= {t3_allowed, t3_term};

    // ---- Whole-sample scan ----
    // Use a matching SAD on arrival if its bit cost is ready. Save early SADs for their turn.
    logic [16:0] wsad_q [9];
    logic [8:0]  wsad_v;
    logic [3:0]  ws_q;           // next candidate to cost
    logic [3:0]  next_full_q;    // next full SAD expected
    logic [16:0] best_cost_q;

    wire        ws_in = int'(ws_q) < NW;
    wire [3:0]  ws_i = ws_in ? ws_q : 4'd0;
    wire        ws_bypass = full_valid && full_index == ws_q;
    wire        ws_sad_ok = ws_in && (wsad_v[ws_i] || ws_bypass);
    wire [16:0] ws_sad = wsad_v[ws_i] ? wsad_q[ws_i] : full_sad;
    wire        ws_go = ws_sad_ok && wterm_v[ws_i];
    wire        full_in = full_valid && int'(full_index) < NW;
    logic       scan_allowed_q;
    wire        best_take = wcost_valid && scan_allowed_q && (wcost_index == 4'd0 || wcost < best_cost_q);
    wire        scan_last = wcost_valid && int'(wcost_index) == NW - 1;

    logic signed [7:0] cand_x_c;
    logic signed [5:0] cand_y_c;
    always_comb begin
        cand_x_c = whole_x(int'(wcost_index), list_dx);
        cand_y_c = whole_y(int'(wcost_index), list_dy);
    end

    // ---- Refinement scan ----
    // Once all eight terms are available, add one cost per clock and compare it one clock later.
    // The final comparison at r_go + 8 selects the vector, cost and unweighted SAD together.
    logic [16:0] rsad_q [8];
    logic        rsad_v, rsad_stage;
    wire         r_have = ref_valid || rsad_v;
    wire         r_go = r_have && rterm_v == 8'hff;
    wire         r_stage_c = rsad_v ? rsad_stage : ref_stage;

    logic        sc_run_q;            // Entry 0 starts the scan. This flag covers entries 1..7.
    logic [2:0]  sc_g_q;              // Entry at the adder input during the scan.
    logic        sc_stage_q;
    wire         add_v = r_go || sc_run_q;
    wire [2:0]   add_g = r_go ? 3'd0 : sc_g_q;
    // Entry zero can enter the adder directly while the other seven are being saved.
    wire [16:0]  add_sad = (r_go && !rsad_v) ? ref_sads[16:0] : rsad_q[add_g];

    logic        a_v_q, a_last_q, a_stage_q;
    logic [2:0]  a_g_q;
    logic [16:0] a_cost_q;
    logic        b_centre_q;          // the best is the centre
    logic [2:0]  b_g_q;               // else entry b_g_q
    logic [16:0] b_cost_q, b_sad_q;

    // Both scans share one memory read and one cost adder.
    wire [3:0]   term_rd = add_v ? {1'b0, add_g} : ws_i;
    wire [16:0]  scan_sad = add_v ? add_sad : ws_sad;
    wire [16:0]  scan_sum = scan_sad + {5'd0, term_mem[term_rd][11:0]};
    always_ff @(posedge clk) scan_allowed_q <= term_mem[term_rd][12];
    logic [16:0] scan_sad_q;

    wire         w_take = a_v_q && scan_allowed_q && a_cost_q < b_cost_q;
    wire         w_centre = w_take ? 1'b0 : b_centre_q;
    wire [2:0]   w_g = w_take ? a_g_q : b_g_q;
    wire [16:0]  w_cost = w_take ? a_cost_q : b_cost_q;
    wire [16:0]  w_sad = w_take ? scan_sad_q : b_sad_q;
    wire         w_last = a_v_q && a_last_q;

    logic signed [7:0] sel_x_c;
    logic signed [5:0] sel_y_c;
    always_comb begin
        if (!a_stage_q) begin
            sel_x_c = p_x_q;
            sel_y_c = p_y_q;
            if (!w_centre) begin
                sel_x_c = p_x_q + 8'(2 * int'(ord_x(int'(w_g))));
                sel_y_c = p_y_q + 6'(2 * int'(ord_y(int'(w_g))));
            end
        end else begin
            sel_x_c = h_x_q;
            sel_y_c = h_y_q;
            if (!w_centre) begin
                sel_x_c = h_x_q + 8'(ord_x(int'(w_g)));
                sel_y_c = h_y_q + 6'(ord_y(int'(w_g)));
            end
        end
    end

    // ---- Scan state and results ----
    // Keep the unweighted SAD aligned with the cost through the comparison.
    always_ff @(posedge clk) begin
        if (rst_q || mb_start) begin
            for (int i = 0; i < 9; i++) begin
                wsad_q[i] <= '0;
            end
            for (int g = 0; g < 8; g++) begin
                rsad_q[g] <= '0;
            end
            wterm_v <= '0;
            rterm_v <= '0;
            wsad_v <= '0;
            ws_q <= '0;
            next_full_q <= '0;
            wcost_valid <= 1'b0;
            wcost_index <= '0;
            wcost <= '0;
            scan_sad_q <= '0;
            best_cost_q <= '0;
            rsad_v <= 1'b0;
            rsad_stage <= 1'b0;
            sc_run_q <= 1'b0;
            sc_g_q <= '0;
            sc_stage_q <= 1'b0;
            a_v_q <= 1'b0;
            a_last_q <= 1'b0;
            a_stage_q <= 1'b0;
            a_g_q <= '0;
            a_cost_q <= '0;
            b_centre_q <= 1'b1;
            b_g_q <= '0;
            b_cost_q <= '0;
            b_sad_q <= '0;
            pel_valid <= 1'b0;
            pel_mv_x <= '0;
            pel_mv_y <= '0;
            pel_cost <= '0;
            pel_sad <= '0;
            p_x_q <= '0;
            p_y_q <= '0;
            half_valid <= 1'b0;
            half_mv_x <= '0;
            half_mv_y <= '0;
            half_cost <= '0;
            half_sad <= '0;
            h_x_q <= '0;
            h_y_q <= '0;
            final_valid <= 1'b0;
            final_mv_x <= '0;
            final_mv_y <= '0;
            final_sad <= '0;
        end else begin
            if (t3_v) begin
                if (whole_term) wterm_v[t3_dst[3:0]] <= 1'b1;
                else rterm_v[r_dst] <= 1'b1;
            end
            if (ws_go || add_v) scan_sad_q <= scan_sad;

            // The zero vector initialises the best cost even when every later vector ties.
            if (full_in) begin
                wsad_q[full_index] <= full_sad;
                wsad_v[full_index] <= 1'b1;
                next_full_q <= next_full_q + 4'd1;
            end
            wcost_valid <= ws_go;
            if (ws_go) begin
                wcost <= scan_sum;
                wcost_index <= ws_q;
                ws_q <= ws_q + 4'd1;
            end
            if (best_take) begin
                best_cost_q <= wcost;
                pel_cost <= wcost;
                pel_sad <= scan_sad_q;
                pel_mv_x <= 16'(cand_x_c);
                pel_mv_y <= 16'(cand_y_c);
                p_x_q <= cand_x_c;
                p_y_q <= cand_y_c;
            end
            if (scan_last) begin
                pel_valid <= 1'b1;
            end

            // Save one refinement set while the adder and comparator work through it.
            if (ref_valid) begin
                for (int g = 0; g < 8; g++) rsad_q[g] <= ref_sads[17*g +: 17];
            end
            if (ref_valid && !r_go) begin
                rsad_v <= 1'b1;
                rsad_stage <= ref_stage;
            end
            if (r_go) begin
                rsad_v <= 1'b0;
                rterm_v <= '0;
                sc_run_q <= 1'b1;
                sc_g_q <= 3'd1;
                sc_stage_q <= r_stage_c;
            end else if (sc_run_q) begin
                sc_g_q <= sc_g_q + 3'd1;
                if (sc_g_q == 3'd7) sc_run_q <= 1'b0;
            end
            a_v_q <= add_v;
            if (add_v) begin
                a_cost_q <= scan_sum;
                a_g_q <= add_g;
                a_last_q <= add_g == 3'd7;
                a_stage_q <= r_go ? r_stage_c : sc_stage_q;
            end
            if (r_go) begin
                // Start with the previous winner so the centre wins ties.
                b_centre_q <= 1'b1;
                b_g_q <= '0;
                b_cost_q <= r_stage_c ? half_cost : pel_cost;
                b_sad_q <= r_stage_c ? half_sad : pel_sad;
            end else if (w_take) begin
                b_centre_q <= 1'b0;
                b_g_q <= a_g_q;
                b_cost_q <= a_cost_q;
                b_sad_q <= scan_sad_q;
            end
            if (w_last && !a_stage_q) begin
                half_valid <= 1'b1;
                half_mv_x <= 16'(sel_x_c);
                half_mv_y <= 16'(sel_y_c);
                half_cost <= w_cost;
                half_sad <= w_sad;
                h_x_q <= sel_x_c;
                h_y_q <= sel_y_c;
            end
            if (w_last && a_stage_q) begin
                final_valid <= 1'b1;
                final_mv_x <= 16'(sel_x_c);
                final_mv_y <= 16'(sel_y_c);
                final_sad <= w_sad;
            end
        end
    end

`ifndef SYNTHESIS
    // Check input ranges, scan order and exclusive access to the term memory and adder.
    always_ff @(posedge clk) begin
        if (!rst && !rst_q && !mb_start) begin
            if (mvp_arm && !mvp_cap_q && (mvp_x > 16'sd67 || mvp_x < -16'sd67 ||
                                                     mvp_y > 16'sd19 || mvp_y < -16'sd19))
                $fatal(1, "subpel_cost: predictor (%0d, %0d) outside x = -67..67 or y = -19..19",
                       mvp_x, mvp_y);
            if (lambda_arm && lambda_valid && !lam_cap_q && mb_lambda > 7'd91)
                $fatal(1, "subpel_cost: lambda %0d above 91", mb_lambda);
            if (full_valid && (full_index != next_full_q || int'(full_index) >= NW))
                $fatal(1, "subpel_cost: full SAD of candidate %0d, expected %0d", full_index, next_full_q);
            if (ref_valid && ((!ref_stage && (!pel_valid || half_valid))
                              || (ref_stage && (!half_valid || final_valid)) || rsad_v || sc_run_q || a_v_q))
                $fatal(1, "subpel_cost: refinement SADs of stage %0d out of turn", ref_stage);
            if (ws_go && add_v)
                $fatal(1, "subpel_cost: overlapping whole and refinement scans");
            if ((ws_go || add_v) && t3_v && term_rd == term_wr)
                $fatal(1, "subpel_cost: term %0d read during replacement", term_rd);
            if (t3_v && int'(t3_dst) >= NT)
                $fatal(1, "subpel_cost: term index %0d outside a set of %0d terms", t3_dst, NT);
        end
    end
`endif
endmodule

`default_nettype wire
