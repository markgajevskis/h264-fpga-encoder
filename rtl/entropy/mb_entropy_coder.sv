// Copyright 2026 Mark Gajevskis
// SPDX-License-Identifier: Apache-2.0

// Encode a macroblock as slice data, including any preceding run of skipped macroblocks.
// The field serialiser sends the skip count for a P picture and the macroblock header.
// For each coded residual block, read levels in scan order and pass them to the CAVLC generator.
// A shared accumulator packs both streams and sends the last partial byte without padding.
//
// Pulse frame_start before the first macroblock. Present all macroblock fields, picture type and
// neighbour counts on start while idle or on mb_done. Keep the level bank available until mb_done.
// On the first row of each slice, ignore the top counts. A skip before the last macroblock
// of the slice extends the run and pulses mb_done two clocks after start.
// The next coded macroblock sends the run, or a final skip sends the run including itself.
// Otherwise timing depends on the coded blocks and output stalls. mb_done follows the drain
// of all writes, including the last partial byte.
`default_nettype none

module mb_entropy_coder #(
    parameter int W_MBS = 80,
    parameter int H_MBS = 45,
    localparam int MB_X_W  = ($clog2(W_MBS) > 1) ? $clog2(W_MBS) : 1
) (
    input  wire clk,
    input  wire rst,
    // Picture boundary and slice type.
    input  wire frame_start,
    input  wire frame_is_p,

    // Hand over one macroblock in raster order. Vector differences use quarter samples.
    input  wire                 start,
    input  wire                 mb_is_skip,
    input  wire                 mb_is_p16,
    input  wire signed [15:0]   mvd_l0_x,
    input  wire signed [15:0]   mvd_l0_y,
    input  wire                 slice_last,
    input  wire [MB_X_W-1:0]    mb_x,
    input  wire                 slice_first_row,
    // Prediction modes, CBP and counts in bit stream order. Each count occupies five bits.
    input  wire [1:0]           i16_mode,
    input  wire [1:0]           chroma_mode,
    input  wire                 cbp_luma_ac,
    input  wire [1:0]           cbp_chroma,
    input  wire [27*5-1:0]      tc_per_block,
    input  wire                 mb_is_inxn,
    input  wire [16*4-1:0]      inxn_chosen_spec,
    input  wire [16*4-1:0]      inxn_pred_spec,
    input  wire [3:0]           cbp_luma_4bits,
    input  wire signed [6:0]    mb_qp_delta,
    // Completion also permits the next start.
    output logic                mb_done,

    // Level bank port B returns one signed level one clock after each index.
    output logic [8:0]          qlevel_b_index,
    input  wire signed [15:0]   qlevel_b_rdata,

    // Bottom row of the macroblock above, low fields first (four luma, two Cb, two Cr).
    input  wire [8*5-1:0]       top_tc_snapshot,

    // Take the low wr_n bits on wr_valid && !wr_stall. A stall holds the current write.
    input  wire                 wr_stall,
    output logic                wr_valid,
    output logic [3:0]          wr_n,
    output logic [7:0]          wr_data,

    // Counts are final on mb_done, before emulation prevention. Header bits exclude mb_skip_run.
    // Texture bits count all accepted CAVLC words.
    output logic [15:0]         metric_header_bits,
    output logic [15:0]         metric_texture_bits
);
    import block_mapping_pkg::*;

    localparam int N_BLOCKS = 27;
    // A picture of skips needs a run equal to the full area. Compute it wide so mb_field_ser
    // rejects any area whose Exp-Golomb code exceeds the 32-bit input to the accumulator.
    localparam longint AREA_MBS = longint'(W_MBS) * H_MBS;
    localparam int MAX_RUN = (AREA_MBS > 65534 || AREA_MBS < 0) ? 65535 : int'(AREA_MBS);
    localparam int RUN_W = ($clog2(MAX_RUN + 1) > 1) ? $clog2(MAX_RUN + 1) : 1;
    // Reserve one slot for a write in flight when the registered stall takes effect.
    localparam int FIFO_DEPTH = 32;
    localparam int FIFO_AW = $clog2(FIFO_DEPTH);
    localparam logic [FIFO_AW:0] FIFO_RESERVED_WATERMARK =
        (FIFO_AW + 1)'(FIFO_DEPTH - 1);

    typedef enum logic [3:0] {
        S_IDLE,
        S_ROUTE,
        S_HEADER,
        S_BLOCK_SETUP,
        S_GEN_START,
        S_Q_STREAM,
        S_WAIT_GEN,
        S_NEXT_BLOCK,
        S_FLUSH,
        S_DRAIN,
        S_DONE
    } state_t;

    state_t state, next_state;

    logic [MB_X_W-1:0] mb_x_q;
    logic              has_top_q;
    logic              frame_is_p_q;
    logic              mb_is_skip_q;
    logic              mb_is_p16_q;
    // The supported differences span +/-134 horizontally and +/-38 vertically.
    logic signed [8:0] mvd_l0_x_q;
    logic signed [6:0] mvd_l0_y_q;
    logic              slice_last_q;
    logic [RUN_W-1:0]  skip_run_q;
    logic [RUN_W-1:0]  run_value_q;
    logic [1:0]        i16_mode_q;
    logic [1:0]        chroma_mode_q;
    logic              cbp_luma_ac_q;
    logic [1:0]        cbp_chroma_q;
    logic [27*5-1:0]   tc_per_block_q;
    logic              mb_is_inxn_q;
    logic [16*4-1:0]   inxn_chosen_spec_q;
    logic [16*4-1:0]   inxn_pred_spec_q;
    logic [3:0]        cbp_luma_4bits_q;
    logic signed [6:0] mb_qp_delta_q;

    logic [4:0] blk_idx;
    logic [4:0] coeff_count_q;
    logic [4:0] issue_count_q;
    logic [4:0] capture_pos_q;
    logic       capture_valid_q;
    logic [15:0] header_bits_q;
    logic [15:0] texture_bits_q;

    assign metric_header_bits = header_bits_q;
    assign metric_texture_bits = texture_bits_q;

    // ---- Neighbour counts ----
    // Convert spatial neighbours to the block order of the standard before indexing the counts.
    logic [4:0] top_luma_row3 [0:3];
    logic [4:0] top_cb_row1   [0:1];
    logic [4:0] top_cr_row1   [0:1];
    logic [4:0] left_luma_col [0:3];
    logic [4:0] left_cb_col   [0:1];
    logic [4:0] left_cr_col   [0:1];

    function automatic logic [4:0] tc_at(input logic [4:0] syntax_idx);
        tc_at = tc_per_block_q[int'(syntax_idx) * 5 +: 5];
    endfunction

    function automatic logic [4:0] luma_tc(input logic [1:0] bi, input logic [1:0] bj);
        logic [3:0] raster;
        logic [3:0] spec;
        begin
            raster  = {bi, bj};
            spec    = LUMA_RASTER_TO_SPEC[raster];
            luma_tc = tc_at(5'd1 + 5'(spec));
        end
    endfunction

    function automatic logic [4:0] chroma_tc(
        input logic comp,
        input logic [0:0] bi,
        input logic [0:0] bj
    );
        logic [1:0] raster;
        logic [1:0] spec;
        begin
            raster = {bi, bj};
            spec = CHROMA_RASTER_TO_SPEC[raster];
            chroma_tc = tc_at((comp ? 5'd23 : 5'd19) + 5'(spec));
        end
    endfunction

    function automatic logic [4:0] average_nc(
        input logic a_avail,
        input logic [4:0] n_a,
        input logic b_avail,
        input logic [4:0] n_b
    );
        // Two full luma blocks and the rounding bit can sum to 33.
        logic [5:0] sum6;
        if (a_avail && b_avail) begin
            sum6 = {1'b0, n_a} + {1'b0, n_b} + 6'd1;
            average_nc = sum6[5:1];
        end else if (a_avail)
            average_nc = n_a;
        else if (b_avail)
            average_nc = n_b;
        else
            average_nc = 5'd0;
    endfunction

    function automatic logic [2:0] nc_to_sel(input logic [4:0] nc);
        if      (nc < 5'd2) nc_to_sel = 3'd0;
        else if (nc < 5'd4) nc_to_sel = 3'd1;
        else if (nc < 5'd8) nc_to_sel = 3'd2;
        else                nc_to_sel = 3'd3;
    endfunction

    // ---- Residual block selection ----
    // Index 0 is I16 DC, 1..16 luma, 17..18 chroma DC, 19..22 Cb AC and 23..26 Cr AC.
    // A gated block consumes no level reads and sends no token.
    function automatic logic block_gated(input logic [4:0] b);
        if (b == 5'd0)
            // Only I16 codes luma DC separately.
            block_gated = mb_is_inxn_q || mb_is_p16_q;
        else if (b >= 5'd1 && b <= 5'd16) begin
            if (mb_is_inxn_q || mb_is_p16_q)
                block_gated = !cbp_luma_4bits_q[CBP_QUAD[4'(b - 5'd1)]];
            else
                block_gated = !cbp_luma_ac_q;
        end else if (b == 5'd17 || b == 5'd18)
            block_gated = (cbp_chroma_q == 2'd0);
        else if (b >= 5'd19 && b <= 5'd26)
            block_gated = (cbp_chroma_q != 2'd2);
        else
            block_gated = 1'b0;
    endfunction

    function automatic logic [4:0] block_coeff_count(input logic [4:0] b);
        if (b == 5'd0)
            block_coeff_count = 5'd16;
        else if (b == 5'd17 || b == 5'd18)
            block_coeff_count = 5'd4;
        else if (b >= 5'd1 && b <= 5'd16)
            block_coeff_count = (mb_is_inxn_q || mb_is_p16_q)
                ? 5'd16 : 5'd15;
        else
            block_coeff_count = 5'd15;
    endfunction

    function automatic logic block_is_chroma_dc(input logic [4:0] b);
        block_is_chroma_dc = (b == 5'd17 || b == 5'd18);
    endfunction

    // The scan tables translate a syntax block and scan position into a level bank index.
    function automatic logic [8:0] coeff_b_index(input logic [4:0] b, input logic [4:0] c);
        logic [4:0] ac_idx;
        begin
            if (b == 5'd0) begin
                coeff_b_index = LUMA_DC_SCAN_B_INDEX[c[3:0]];
            end else if (b <= 5'd16) begin
                coeff_b_index = (mb_is_inxn_q || mb_is_p16_q)
                    ? LUMA_LVL16_SCAN_B_INDEX[4'(b - 5'd1)][c[3:0]]
                    : LUMA_AC_SCAN_B_INDEX[4'(b - 5'd1)][c[3:0]];
            end else if (b == 5'd17) begin
                coeff_b_index = CHROMA_DC_SCAN_B_INDEX[0][c[1:0]];
            end else if (b == 5'd18) begin
                coeff_b_index = CHROMA_DC_SCAN_B_INDEX[1][c[1:0]];
            end else begin
                ac_idx = b - 5'd19;
                coeff_b_index = CHROMA_AC_SCAN_B_INDEX[ac_idx[2:0]][c[3:0]];
            end
        end
    endfunction

    // ---- Token context ----
    // Average available left and top counts, rounding up. I16 DC uses the neighbours of
    // the top-left luma block. Chroma DC bypasses this calculation at table selection.
    function automatic logic [4:0] block_nc(input logic [4:0] b);
        logic [4:0] n_a, n_b;
        logic       a_avail, b_avail;
        logic [3:0] bi_bj;
        logic [1:0] bi_l, bj_l;
        logic       comp_c;
        logic [1:0] k_c;
        logic       bi_c, bj_c;
        begin
            n_a = 5'd0;
            n_b = 5'd0;
            a_avail = 1'b0;
            b_avail = 1'b0;

            if (b == 5'd0) begin
                a_avail = (mb_x_q != '0);
                b_avail = has_top_q;
                n_a = left_luma_col[0];
                n_b = top_luma_row3[0];
            end else if (b >= 5'd1 && b <= 5'd16) begin
                bi_bj = LUMA_SPEC_BI_BJ[4'(b - 5'd1)];
                bi_l = bi_bj[3:2];
                bj_l = bi_bj[1:0];
                if (bj_l != 2'd0) begin
                    a_avail = 1'b1;
                    n_a = luma_tc(bi_l, bj_l - 2'd1);
                end else begin
                    a_avail = (mb_x_q != '0);
                    n_a = left_luma_col[bi_l];
                end
                if (bi_l != 2'd0) begin
                    b_avail = 1'b1;
                    n_b = luma_tc(bi_l - 2'd1, bj_l);
                end else begin
                    b_avail = has_top_q;
                    n_b = top_luma_row3[bj_l];
                end
            end else if (b >= 5'd19 && b <= 5'd26) begin
                comp_c = (b >= 5'd23);
                k_c = comp_c ? 2'(b - 5'd23) : 2'(b - 5'd19);
                bi_c = k_c[1];
                bj_c = k_c[0];
                if (bj_c) begin
                    a_avail = 1'b1;
                    n_a = chroma_tc(comp_c, bi_c, 1'b0);
                end else begin
                    a_avail = (mb_x_q != '0);
                    n_a = comp_c ? left_cr_col[bi_c] : left_cb_col[bi_c];
                end
                if (bi_c) begin
                    b_avail = 1'b1;
                    n_b = chroma_tc(comp_c, 1'b0, bj_c);
                end else begin
                    b_avail = has_top_q;
                    n_b = comp_c ? top_cr_row1[bj_c] : top_cb_row1[bj_c];
                end
            end else begin
                // Chroma DC has a table of its own (nC = -1, selector 4). This count is not used.
                a_avail = 1'b1;
                b_avail = 1'b0;
                n_a = 5'd4;
            end
            block_nc = average_nc(a_avail, n_a, b_avail, n_b);
        end
    endfunction

    logic [4:0] blk_nc_w;
    logic [2:0] blk_nc_sel_w;
    logic [4:0] blk_n_coeff_w;
    logic       blk_is_cdc_w;
    always_comb begin
        blk_nc_w = block_nc(blk_idx);
        blk_nc_sel_w = block_is_chroma_dc(blk_idx) ? 3'd4 : nc_to_sel(blk_nc_w);
        blk_n_coeff_w = block_coeff_count(blk_idx);
        blk_is_cdc_w = block_is_chroma_dc(blk_idx);
    end

    // ---- Header fields ----
    // Hold the captured parameters throughout the serialiser's sequence of words.
    logic ser_start;
    logic ser_cw_valid, ser_cw_ready, ser_cw_mb, ser_cw_last;
    logic [5:0] ser_cw_length;
    logic [31:0] ser_cw_value;
    mb_field_ser #(.RUN_W(RUN_W), .MAX_RUN(MAX_RUN)) u_fields (
        .clk(clk),
        .rst(rst),
        .start(ser_start),
        .run_present(frame_is_p_q),
        .run_value(run_value_q),
        .mb_present(!mb_is_skip_q),
        .slice_is_p(frame_is_p_q),
        .mb_is_inxn(mb_is_inxn_q),
        .mb_is_p16(mb_is_p16_q),
        .i16_mode(i16_mode_q),
        .cbp_luma_ac(cbp_luma_ac_q),
        .cbp_luma_4bits(cbp_luma_4bits_q),
        .cbp_chroma(cbp_chroma_q),
        .chroma_mode(chroma_mode_q),
        .chosen_modes(inxn_chosen_spec_q),
        .pred_modes(inxn_pred_spec_q),
        .mvd_x(mvd_l0_x_q),
        .mvd_y(mvd_l0_y_q),
        .mb_qp_delta(mb_qp_delta_q),
        .cw_valid(ser_cw_valid),
        .cw_ready(ser_cw_ready),
        .cw_length(ser_cw_length),
        .cw_value(ser_cw_value),
        .cw_mb(ser_cw_mb),
        .cw_last(ser_cw_last)
    );

    // ---- Residual words ----
    // Collection of one block can overlap output of another. Count outstanding blocks
    // so the accumulator flush waits for every codeword.
    logic gen_start, gen_done, gen_start_ready;
    logic [5:0] gen_outstanding_q;
    logic gen_level_valid, gen_level_ready;
    logic [3:0] gen_level_pos;
    logic signed [15:0] gen_level;
    logic gen_cw_valid, gen_cw_ready;
    logic [5:0] gen_cw_length;
    logic [31:0] gen_cw_value;

    cavlc_block_gen u_cavlc_gen (
        .clk(clk),
        .rst(rst),
        .start(gen_start),
        .start_ready(gen_start_ready),
        .n_coeff(blk_n_coeff_w),
        .nc_sel(blk_nc_sel_w),
        .is_chroma_dc(blk_is_cdc_w),
        .level_valid(gen_level_valid),
        .level_ready(gen_level_ready),
        .level_pos(gen_level_pos),
        .level(gen_level),
        .cw_valid(gen_cw_valid),
        .cw_ready(gen_cw_ready),
        .cw_length(gen_cw_length),
        .cw_value(gen_cw_value),
        .done(gen_done)
    );

    logic merge_flush, merge_empty;
    logic merge_drain_stall_q, merge_drain_stall_n;
    logic merge_wr_valid;
    logic [3:0] merge_wr_n;
    logic [7:0] merge_wr_data;

    // Header and residual words share a continuous bit stream with no alignment between them.
    logic header_phase;
    logic merge_in_valid, merge_in_ready;
    logic [5:0] merge_in_length;
    logic [31:0] merge_in_value;
    always_comb begin
        header_phase = (state == S_HEADER);
        merge_in_valid = header_phase ? ser_cw_valid : gen_cw_valid;
        merge_in_length = header_phase ? ser_cw_length : gen_cw_length;
        merge_in_value = header_phase ? ser_cw_value : gen_cw_value;
        ser_cw_ready = header_phase && merge_in_ready;
        gen_cw_ready = !header_phase && merge_in_ready;
    end

    cavlc_merge64 u_cavlc_merge (
        .clk(clk),
        .rst(rst),
        .in_valid(merge_in_valid),
        .in_ready(merge_in_ready),
        .in_length(merge_in_length),
        .in_value(merge_in_value),
        .flush(merge_flush),
        .empty(merge_empty),
        .drain_stall(merge_drain_stall_q),
        .wr_valid(merge_wr_valid),
        .wr_n(merge_wr_n),
        .wr_data(merge_wr_data)
    );

    // ---- Level reads ----
    // Request position zero as the generator starts. It accepts all subsequent levels
    // at one per clock, even when its output is stalled.
    logic q_issue_valid;
    logic [4:0] q_issue_pos;
    logic gen_level_fire;
    always_comb begin
        q_issue_valid = 1'b0;
        q_issue_pos = 5'd0;
        if (gen_start) begin
            q_issue_valid = 1'b1;
            q_issue_pos = 5'd0;
        end else if ((state == S_Q_STREAM) &&
                     (issue_count_q < coeff_count_q)) begin
            q_issue_valid = 1'b1;
            q_issue_pos = issue_count_q;
        end
    end

    assign qlevel_b_index = q_issue_valid
        ? coeff_b_index(blk_idx, q_issue_pos) : 9'd0;
    assign gen_level_valid = (state == S_Q_STREAM) && capture_valid_q;
    assign gen_level_pos = capture_pos_q[3:0];
    assign gen_level = qlevel_b_rdata;
    assign gen_level_fire = gen_level_valid && gen_level_ready;

    // ---- Output queue ----
    // Each entry holds the data and its valid bit count.
    logic raw_wr_valid;
    logic [3:0] raw_wr_n;
    logic [7:0] raw_wr_data;
    always_comb begin
        raw_wr_valid = merge_wr_valid;
        raw_wr_n = merge_wr_n;
        raw_wr_data = merge_wr_data;
    end

    logic [11:0] fifo_mem [0:FIFO_DEPTH-1];
    logic [FIFO_AW-1:0] fifo_rd_ptr, fifo_wr_ptr;
    logic [FIFO_AW:0] fifo_count;
    logic fifo_empty, fifo_full, fifo_pop, fifo_push;
    logic fifo_source_ready;
    logic [FIFO_AW:0] fifo_projected_count;

    assign fifo_empty = (fifo_count == '0);
    assign fifo_full = (fifo_count == FIFO_DEPTH[FIFO_AW:0]);
    assign fifo_pop = !fifo_empty && !wr_stall;
    // A simultaneous pop makes room for a write even when full.
    assign fifo_source_ready = !fifo_full || fifo_pop;
    assign fifo_push = raw_wr_valid && fifo_source_ready;

    always_comb begin
        fifo_projected_count = fifo_count;
        unique case ({fifo_push, fifo_pop})
            2'b10: fifo_projected_count = fifo_count + 1'b1;
            2'b01: fifo_projected_count = fifo_count - 1'b1;
            default: ;
        endcase
        // The accumulator can launch a write on this edge before it sees the stall.
        merge_drain_stall_n =
            (fifo_projected_count >=
             FIFO_RESERVED_WATERMARK);
    end

    always_comb begin
        wr_valid = !fifo_empty;
        wr_n = fifo_empty ? 4'd0 : fifo_mem[fifo_rd_ptr][11:8];
        wr_data = fifo_empty ? 8'd0 : fifo_mem[fifo_rd_ptr][7:0];
    end

    // ---- Macroblock schedule ----
    // Only a non-final skip can complete without starting the serialiser.
    logic route_skip_only;
    always_comb begin
        route_skip_only = frame_is_p_q && mb_is_skip_q && !slice_last_q;
        ser_start = (state == S_ROUTE) && !route_skip_only;
        gen_start = (state == S_GEN_START) && gen_start_ready;
        merge_flush = (state == S_FLUSH);
    end

    always_comb begin
        next_state = state;
        case (state)
            S_IDLE:
                next_state = start ? S_ROUTE : S_IDLE;
            S_ROUTE:
                next_state = route_skip_only ? S_DONE : S_HEADER;
            S_HEADER:
                if (ser_cw_valid && ser_cw_ready && ser_cw_last)
                    next_state = mb_is_skip_q ? S_FLUSH : S_BLOCK_SETUP;
            S_BLOCK_SETUP:
                next_state = block_gated(blk_idx) ? S_NEXT_BLOCK : S_GEN_START;
            S_GEN_START:
                next_state = gen_start_ready ? S_Q_STREAM : S_GEN_START;
            S_Q_STREAM:
                next_state = (gen_level_fire &&
                              (capture_pos_q == coeff_count_q - 5'd1))
                    ? S_NEXT_BLOCK : S_Q_STREAM;
            S_WAIT_GEN:
                next_state = (gen_outstanding_q == 6'd0) ? S_FLUSH : S_WAIT_GEN;
            S_NEXT_BLOCK:
                next_state = (blk_idx == 5'(N_BLOCKS - 1))
                    ? S_WAIT_GEN : S_BLOCK_SETUP;
            S_FLUSH:
                next_state = merge_empty ? S_DRAIN : S_FLUSH;
            // Test the projected count so the last transfer can finish the macroblock.
            S_DRAIN:
                next_state = (fifo_projected_count == '0) ? S_DONE : S_DRAIN;
            S_DONE:
                next_state = start ? S_ROUTE : S_IDLE;
            default:
                next_state = S_IDLE;
        endcase
    end

    // ---- Macroblock state ----
    // Keep the run and left edge across starts. Replace the top edge on each handover.
    always_ff @(posedge clk) begin
        if (rst) begin
            state <= S_IDLE;
            mb_x_q <= '0;
            has_top_q <= 1'b0;
            frame_is_p_q <= 1'b0;
            mb_is_skip_q <= 1'b0;
            mb_is_p16_q <= 1'b0;
            mvd_l0_x_q <= 9'sd0;
            mvd_l0_y_q <= 7'sd0;
            slice_last_q <= 1'b0;
            skip_run_q <= '0;
            run_value_q <= '0;
            i16_mode_q <= 2'd0;
            chroma_mode_q <= 2'd0;
            cbp_luma_ac_q <= 1'b0;
            cbp_chroma_q <= 2'd0;
            tc_per_block_q <= '0;
            mb_is_inxn_q <= 1'b0;
            inxn_chosen_spec_q <= '0;
            inxn_pred_spec_q <= '0;
            cbp_luma_4bits_q <= 4'd0;
            mb_qp_delta_q <= 7'sd0;
            blk_idx <= 5'd0;
            coeff_count_q <= 5'd0;
            issue_count_q <= 5'd0;
            capture_pos_q <= 5'd0;
            capture_valid_q <= 1'b0;
            header_bits_q <= 16'd0;
            texture_bits_q <= 16'd0;
            gen_outstanding_q <= 6'd0;
            mb_done <= 1'b0;
            fifo_rd_ptr <= '0;
            fifo_wr_ptr <= '0;
            fifo_count <= '0;
            merge_drain_stall_q <= 1'b0;
            for (int i = 0; i < 4; i++) begin
                top_luma_row3[i] <= 5'd0;
                left_luma_col[i] <= 5'd0;
            end
            for (int i = 0; i < 2; i++) begin
                top_cb_row1[i] <= 5'd0;
                top_cr_row1[i] <= 5'd0;
                left_cb_col[i] <= 5'd0;
                left_cr_col[i] <= 5'd0;
            end
        end else begin
            case ({gen_start, gen_done})
                2'b10: gen_outstanding_q <= gen_outstanding_q + 6'd1;
                2'b01: gen_outstanding_q <= gen_outstanding_q - 6'd1;
                default: ;
            endcase
            state <= next_state;
            mb_done <= (next_state == S_DONE);

            if (frame_start) begin
                skip_run_q <= '0;
                for (int i = 0; i < 4; i++)
                    left_luma_col[i] <= 5'd0;
                for (int i = 0; i < 2; i++) begin
                    left_cb_col[i] <= 5'd0;
                    left_cr_col[i] <= 5'd0;
                end
            end

            if ((state == S_IDLE || state == S_DONE) && start) begin
                mb_x_q <= mb_x;
                has_top_q <= !slice_first_row;
                frame_is_p_q <= frame_is_p;
                mb_is_skip_q <= mb_is_skip;
                mb_is_p16_q <= mb_is_p16;
                mvd_l0_x_q <= mvd_l0_x[8:0];
                mvd_l0_y_q <= mvd_l0_y[6:0];
`ifndef SYNTHESIS
                // Check the class and, before narrowing it, the vector difference. Unknown values
                // fail, too.
                if ($isunknown({mb_is_skip, mb_is_p16, mb_is_inxn}) || !$onehot0({mb_is_skip, mb_is_p16, mb_is_inxn}))
                    $fatal(1, "mb_entropy_coder: skip %0d, P16x16 %0d and I4x4 %0d are unknown or not exclusive",
                           mb_is_skip, mb_is_p16, mb_is_inxn);
                if (!frame_is_p && (mb_is_skip || mb_is_p16))
                    $fatal(1, "mb_entropy_coder: skip or P16x16 in an I picture");
                if ((mb_is_p16 && ((mvd_l0_x < -16'sd134) || (mvd_l0_x > 16'sd134) ||
                                   (mvd_l0_y < -16'sd38) || (mvd_l0_y > 16'sd38))) !== 1'b0)
                    $fatal(1, "mb_entropy_coder: vector difference unknown or outside x +/-134, y +/-38");
`endif
                slice_last_q <= slice_last;
                run_value_q <= mb_is_skip
                    ? skip_run_q + RUN_W'(1) : skip_run_q;
                i16_mode_q <= i16_mode;
                chroma_mode_q <= chroma_mode;
                cbp_luma_ac_q <= cbp_luma_ac;
                cbp_chroma_q <= cbp_chroma;
                tc_per_block_q <= tc_per_block;
                mb_is_inxn_q <= mb_is_inxn;
                inxn_chosen_spec_q <= inxn_chosen_spec;
                inxn_pred_spec_q <= inxn_pred_spec;
                cbp_luma_4bits_q <= cbp_luma_4bits;
                mb_qp_delta_q <= mb_qp_delta;
                blk_idx <= 5'd0;
                coeff_count_q <= 5'd0;
                issue_count_q <= 5'd0;
                capture_pos_q <= 5'd0;
                capture_valid_q <= 1'b0;
                header_bits_q <= 16'd0;
                texture_bits_q <= 16'd0;
                for (int i = 0; i < 4; i++) begin
                    top_luma_row3[i] <= (slice_first_row || mb_is_skip)
                        ? 5'd0 : top_tc_snapshot[i*5 +: 5];
                    if (mb_is_skip)
                        left_luma_col[i] <= 5'd0;
                end
                for (int i = 0; i < 2; i++) begin
                    top_cb_row1[i] <= (slice_first_row || mb_is_skip)
                        ? 5'd0 : top_tc_snapshot[(4+i)*5 +: 5];
                    top_cr_row1[i] <= (slice_first_row || mb_is_skip)
                        ? 5'd0 : top_tc_snapshot[(6+i)*5 +: 5];
                    if (mb_is_skip) begin
                        left_cb_col[i] <= 5'd0;
                        left_cr_col[i] <= 5'd0;
                    end
                end
                if (frame_is_p) begin
                    if (mb_is_skip && !slice_last)
                        skip_run_q <= skip_run_q + RUN_W'(1);
                    else
                        skip_run_q <= '0;
                end else begin
                    skip_run_q <= '0;
                end
            end

            if (!((state == S_IDLE || state == S_DONE) && start)) begin
                if (gen_cw_valid && gen_cw_ready)
                    texture_bits_q <= texture_bits_q + 16'(gen_cw_length);
                if (ser_cw_valid && ser_cw_ready && ser_cw_mb)
                    header_bits_q <= header_bits_q + 16'(ser_cw_length);
            end

            if (state == S_BLOCK_SETUP && !block_gated(blk_idx)) begin
                coeff_count_q <= block_coeff_count(blk_idx);
                issue_count_q <= 5'd0;
            end

            // Delay the scan position to match the synchronous level read.
            capture_valid_q <= q_issue_valid;
            if (q_issue_valid) begin
                capture_pos_q <= q_issue_pos;
                issue_count_q <= q_issue_pos + 5'd1;
            end

            if (state == S_NEXT_BLOCK && blk_idx != 5'(N_BLOCKS - 1))
                blk_idx <= blk_idx + 5'd1;

            // Save the rightmost counts for the next macroblock. A skip supplies zeros.
            if (state == S_DRAIN && fifo_projected_count == '0) begin
                for (int bi = 0; bi < 4; bi++) begin
                    logic [3:0] raster;
                    logic [3:0] spec;
                    raster = {2'(bi), 2'd3};
                    spec = LUMA_RASTER_TO_SPEC[raster];
                    left_luma_col[bi] <= mb_is_skip_q
                        ? 5'd0 : tc_at(5'd1 + 5'(spec));
                end
                for (int bi = 0; bi < 2; bi++) begin
                    logic [1:0] raster;
                    logic [1:0] spec;
                    raster = {1'(bi), 1'b1};
                    spec = CHROMA_RASTER_TO_SPEC[raster];
                    left_cb_col[bi] <= mb_is_skip_q
                        ? 5'd0 : tc_at(5'd19 + 5'(spec));
                    left_cr_col[bi] <= mb_is_skip_q
                        ? 5'd0 : tc_at(5'd23 + 5'(spec));
                end
            end

            if (fifo_push)
                fifo_mem[fifo_wr_ptr] <= {raw_wr_n, raw_wr_data};
            if (fifo_push)
                fifo_wr_ptr <= fifo_wr_ptr + FIFO_AW'(1);
            if (fifo_pop)
                fifo_rd_ptr <= fifo_rd_ptr + FIFO_AW'(1);
            unique case ({fifo_push, fifo_pop})
                2'b10: fifo_count <= fifo_count + {{FIFO_AW{1'b0}}, 1'b1};
                2'b01: fifo_count <= fifo_count - {{FIFO_AW{1'b0}}, 1'b1};
                default: ;
            endcase
            merge_drain_stall_q <= merge_drain_stall_n;

            // Check uninterrupted level transfers and space for every accumulator write.
            if (gen_level_valid) begin
`ifndef SYNTHESIS
                if (!(gen_level_ready))
                    $fatal(1, "mb_entropy_coder: generator stalled during a block of levels");
`endif
            end
            if (merge_wr_valid) begin
`ifndef SYNTHESIS
                if (!(fifo_source_ready))
                    $fatal(1, "mb_entropy_coder: no room for an accumulator write");
`endif
            end
`ifndef SYNTHESIS
            if (state == S_DRAIN && fifo_push)
                $fatal(1, "mb_entropy_coder: write to the output queue during final drain");
`endif
        end
    end
endmodule

`default_nettype wire
