// Copyright 2026 Mark Gajevskis
// SPDX-License-Identifier: Apache-2.0

// Compare intra modes with three groups of four absolute difference lanes.
// Each clock all three groups process the same four source samples. Each luma block
// passes through four phases of four rows. The first three compare all nine I4x4
// modes and the fourth contributes to three I16 sums. Chroma uses the I16 routing.
//
//                  group a       group b       group c
//   phase A           4             6             0
//   phase B           3             7             1
//   phase C           5             8             2
//   I16, chroma   horizontal       DC          vertical
//
// Load edges and chroma before raising mb_eval_start. Keep them through mb_eval_done.
// Supply 16 previews with the same mb_tag and preview_mode high. Hold each start or
// regen_start and its inputs until accepted, then lower it before requesting again.
// Keep the ring stable until the next acceptance. Consume each result when valid.
//
// With no rebuilds, DC setup issues 24 edge words. The first preview can start on
// the last of those clocks. Relative to a preview accepted at clock P, issue I4x4
// rows at P+1 through P+12 and I16 at P+13 through P+16. The next preview can start
// at P+16. done marks the block result at P+21. For the last preview, Cb then Cr
// issue at P+17 through P+48. I16 is ready at P+25 and mb_eval_done rises at P+57.
//
// A rebuild can start from P+13 and takes priority over a preview. Acceptance at R
// reserves R+1 through R+4 for its rows and pauses the other job. regen_valid marks
// rows at R+4 through R+7. Another request can be accepted as early as R+7.
module eval_lanes (
    input  logic          clk,
    input  logic          rst,
    // Edge addresses 0..7 hold Y, 8..11 Cb and 12..15 Cr, top before left.
    // Chroma source words use 0..15 for Cb and 16..31 for Cr. Low byte comes first.
    input  logic          edge_we,
    input  logic [3:0]    edge_waddr,
    input  logic          chroma_we,
    input  logic [4:0]    chroma_waddr,
    input  logic [31:0]   load_data,
    // The ring arrives one clock after acceptance. Indices run from the bottom
    // left through the corner to the far right. Source reads are combinational.
    output logic          ring_rebuild,
    input  logic [7:0]    ring_q [13],
    input  logic          avail_q [4],
    output logic [5:0]    src_raddr,
    input  logic [31:0]   src_rdata,

    // Tagged I4x4 preview and the winning mode for done_blk.
    input  logic          start,
    input  logic [3:0]    blk,
    input  logic          preview_mode,
    input  logic          mb_tag,
    output logic          start_accepted,
    output logic          done,
    output logic [3:0]    done_blk,
    output logic [3:0]    best_mode_q,

    // Macroblock setup and results. I16 and I4x4 sums cover luma only.
    input  logic          mb_eval_start,
    input  logic          i16_top_av,
    input  logic          i16_left_av,
    output logic          mb_eval_done,
    output logic [1:0]    i16_best_q,
    output logic [16:0]   i16_best_sad_q,
    output logic [1:0]    chroma_best_q,
    output logic [16:0]   inxn_preview_sum_q,

    // Tail rebuild. regen_row_next indexes the row due next clock for synchronous source reads.
    input  logic          regen_start,
    input  logic [3:0]    regen_mode,
    output logic          regen_accepted,
    output logic          regen_valid,
    output logic [1:0]    regen_row_next,
    output logic [7:0]    regen_px [4]
);
    logic [1:0] regen_row;
    localparam logic [1:0] PH_A = 2'd0;
    localparam logic [1:0] PH_B = 2'd1;
    localparam logic [1:0] PH_C = 2'd2;
    localparam logic [1:0] PH_D = 2'd3;

    // ---- Job scheduling ----
    // All jobs end at count 31. DC setup starts at 8, a block at 16 and chroma at 0.
    // Low bits select the phase and row for luma, or block and row within a chroma plane.
    logic       dc_job_q, blk_job_q, chr_job_q;
    logic [4:0] cnt_q;
    logic [3:0] blk_q;
    logic       counted_q;
    logic       open_q, tag_q;
    logic [3:0] previews_q;
    logic       top_av_q, left_av_q;
    logic       start_seen_q, regen_seen_q, mb_seen_q;

    logic       rb_s0_q, rb_s1_q, rb_s2_q, rb_s3_q;
    logic [1:0] rb_row_q, rb_phase_q, rb_group_q;

    // A preview can take the last issue clock of a job unless chroma follows.
    // Rebuilds can interrupt any job once its I4x4 rows have left the ring.
    wire mb_accept   = mb_eval_start && !mb_seen_q;
    wire job_last    = (cnt_q == 5'd31) && !rb_s0_q;
    wire chroma_next = blk_job_q && counted_q && (previews_q == 4'd15);
    wire lanes_free  = !(dc_job_q || blk_job_q || chr_job_q) ||
                       (job_last && !chroma_next);
    wire rb_busy     = rb_s0_q || rb_s1_q || rb_s2_q;
    wire rb_accept   = regen_start && !regen_seen_q && !rb_busy &&
                       !(blk_job_q && (cnt_q[3:2] != PH_D));
    wire accept      = start && !start_seen_q && lanes_free && !rb_busy &&
                       !rb_accept && !mb_accept;

    assign start_accepted = accept;
    assign regen_accepted = rb_accept;
    assign ring_rebuild   = rb_accept;

    always_ff @(posedge clk) begin
        if (rst) begin
            dc_job_q <= 1'b0;
            blk_job_q <= 1'b0;
            chr_job_q <= 1'b0;
            cnt_q <= 5'd0;
            blk_q <= 4'd0;
            counted_q <= 1'b0;
            open_q <= 1'b0;
            tag_q <= 1'b0;
            previews_q <= 4'd0;
            top_av_q <= 1'b0;
            left_av_q <= 1'b0;
            start_seen_q <= 1'b0;
            regen_seen_q <= 1'b0;
            mb_seen_q <= 1'b0;
            rb_s0_q <= 1'b0;
            rb_row_q <= 2'd0;
            rb_phase_q <= PH_A;
            rb_group_q <= 2'd0;
        end else begin
            // A waiting request stays eligible. Once accepted it must go low to rearm.
            start_seen_q <= start && (start_seen_q || accept);
            regen_seen_q <= regen_start && (regen_seen_q || rb_accept);
            mb_seen_q <= mb_eval_start;

            if (mb_accept)
                cnt_q <= 5'd8;
            else if (accept)
                cnt_q <= 5'd16;
            else if ((dc_job_q || blk_job_q || chr_job_q) && !rb_s0_q)
                cnt_q <= cnt_q + 5'd1;

            if (job_last) begin
                dc_job_q <= 1'b0;
                blk_job_q <= 1'b0;
                chr_job_q <= chroma_next;
                if (chroma_next)
                    open_q <= 1'b0;
                if (blk_job_q && counted_q)
                    previews_q <= previews_q + 4'd1;
            end
            if (accept) begin
                blk_job_q <= 1'b1;
                blk_q <= blk;
                counted_q <= preview_mode && open_q && (mb_tag == tag_q);
            end
            if (mb_accept) begin
                dc_job_q <= 1'b1;
                blk_job_q <= 1'b0;
                chr_job_q <= 1'b0;
                open_q <= 1'b1;
                tag_q <= mb_tag;
                previews_q <= 4'd0;
                top_av_q <= i16_top_av;
                left_av_q <= i16_left_av;
            end

            // Translate the chosen mode back to its phase and lane group.
            if (rb_accept) begin
                rb_s0_q <= 1'b1;
                rb_row_q <= 2'd0;
                case (regen_mode)
                    4'd4, 4'd6, 4'd0: rb_phase_q <= PH_A;
                    4'd3, 4'd7, 4'd1: rb_phase_q <= PH_B;
                    default:          rb_phase_q <= PH_C;
                endcase
                rb_group_q <= (regen_mode < 4'd3) ? 2'd2 : (regen_mode < 4'd6) ? 2'd0 : 2'd1;
            end else if (rb_s0_q) begin
                rb_row_q <= rb_row_q + 2'd1;
                if (rb_row_q == 2'd3)
                    rb_s0_q <= 1'b0;
            end
        end
    end

    // ---- Stage 0. Row issue ----
    // A rebuild borrows the prediction path for four clocks. Repeat row zero for
    // I4x4 DC because only that row routes both edge sums to the averaging circuit.
    wire       rb_dc    = (rb_phase_q == PH_C) && (rb_group_q == 2'd2);
    wire [1:0] phase_s0 = rb_s0_q ? rb_phase_q : cnt_q[3:2];
    wire [1:0] row_s0   = rb_s0_q ? (rb_dc ? 2'd0 : rb_row_q) : cnt_q[1:0];
    wire       flat_s0  = !rb_s0_q && (chr_job_q || (blk_job_q && cnt_q[3:2] == PH_D));
    wire       i4_s0    = !rb_s0_q && blk_job_q && (cnt_q[3:2] != PH_D);
    wire       wide_s0  = !rb_s0_q && (dc_job_q || chr_job_q ||
                                       (blk_job_q && cnt_q[3:2] == PH_D && counted_q));
    // A sum spans one DC mean, both chroma planes, one I4x4 phase or all 256 I16 samples.
    logic first_s0, last_s0;
    always_comb begin
        if (dc_job_q) begin
            first_s0 = cnt_q[4] ? !cnt_q[0] : (cnt_q[2:0] == 3'd0);
            last_s0  = cnt_q[4] ?  cnt_q[0] : (cnt_q[2:0] == 3'd7);
        end else if (chr_job_q) begin
            first_s0 = (cnt_q == 5'd0);
            last_s0  = (cnt_q == 5'd31);
        end else begin
            first_s0 = (cnt_q[1:0] == 2'd0) && (cnt_q[3:2] != PH_D || previews_q == 4'd0);
            last_s0  = (cnt_q[1:0] == 2'd3) && (cnt_q[3:2] != PH_D || previews_q == 4'd15);
        end
    end

    // Carry the operation and sum boundaries alongside each row through accumulation.
    logic [1:0] phase_s1_q, phase_s2_q, phase_s3_q, phase_s4_q, row_s1_q;
    logic       flat_s1_q;
    logic       i4_s1_q, i4_s2_q, i4_s3_q, i4_s4_q;
    logic       wide_s1_q, wide_s2_q, wide_s3_q, wide_s4_q;
    logic       dc_s1_q, dc_s2_q, dc_s3_q, dc_s4_q;
    logic       chr_s1_q, chr_s2_q, chr_s3_q, chr_s4_q;
    logic       first_s1_q, first_s2_q, first_s3_q, first_s4_q;
    logic       last_s1_q, last_s2_q, last_s3_q, last_s4_q;
    always_ff @(posedge clk) begin
        if (rst) begin
            {rb_s1_q, rb_s2_q, rb_s3_q} <= 3'd0;
            {i4_s1_q, i4_s2_q, i4_s3_q, i4_s4_q} <= 4'd0;
            {chr_s1_q, chr_s2_q, chr_s3_q, chr_s4_q} <= 4'd0;
            {first_s1_q, first_s2_q, first_s3_q, first_s4_q} <= 4'd0;
            {last_s1_q, last_s2_q, last_s3_q, last_s4_q} <= 4'd0;
            {phase_s1_q, phase_s2_q, phase_s3_q, phase_s4_q} <= 8'd0;
            row_s1_q <= 2'd0;
            flat_s1_q <= 1'b0;
        end else begin
            {rb_s1_q, rb_s2_q, rb_s3_q} <= {rb_s0_q, rb_s1_q, rb_s2_q};
            {i4_s1_q, i4_s2_q, i4_s3_q, i4_s4_q} <= {i4_s0, i4_s1_q, i4_s2_q, i4_s3_q};
            {chr_s1_q, chr_s2_q, chr_s3_q, chr_s4_q} <= {chr_job_q, chr_s1_q, chr_s2_q, chr_s3_q};
            {first_s1_q, first_s2_q, first_s3_q, first_s4_q} <=
                {first_s0, first_s1_q, first_s2_q, first_s3_q};
            {last_s1_q, last_s2_q, last_s3_q, last_s4_q} <=
                {last_s0, last_s1_q, last_s2_q, last_s3_q};
            {phase_s1_q, phase_s2_q, phase_s3_q, phase_s4_q} <=
                {phase_s0, phase_s1_q, phase_s2_q, phase_s3_q};
            row_s1_q <= row_s0;
            flat_s1_q <= flat_s0;
        end
        // Cancel outstanding macroblock sums on the next macroblock start.
        if (rst || mb_accept) begin
            {wide_s1_q, wide_s2_q, wide_s3_q, wide_s4_q} <= 4'd0;
            {dc_s1_q, dc_s2_q, dc_s3_q, dc_s4_q} <= 4'd0;
        end else begin
            {wide_s1_q, wide_s2_q, wide_s3_q, wide_s4_q} <=
                {wide_s0, wide_s1_q, wide_s2_q, wide_s3_q};
            {dc_s1_q, dc_s2_q, dc_s3_q, dc_s4_q} <=
                {dc_job_q && !rb_s0_q, dc_s1_q, dc_s2_q, dc_s3_q};
        end
    end

    // ---- Source and edge reads ----
    // I16 and chroma read the left word on row zero and the top word one clock later.
    // During DC setup read a single usable edge twice so the divisor stays constant.
    // With no neighbours, feed 128 to every lane of the edge sum.
    (* ram_style = "distributed" *) logic [31:0] edge_mem [0:15];
    (* ram_style = "distributed" *) logic [31:0] chroma_mem [0:31];
    always_ff @(posedge clk) begin
        if (edge_we)
            edge_mem[edge_waddr] <= load_data;
        if (chroma_we)
            chroma_mem[chroma_waddr] <= load_data;
    end

    wire [1:0] bi = {blk_q[3], blk_q[1]};
    wire [1:0] bj = {blk_q[2], blk_q[0]};
    wire dc_chroma = cnt_q[4];
    wire dc_top_ok = top_av_q && !(dc_chroma && cnt_q[2:1] == 2'd2 && left_av_q);
    wire dc_left_ok = left_av_q && !(dc_chroma && cnt_q[2:1] == 2'd1 && top_av_q);
    wire dc_left = (dc_chroma ? cnt_q[0] : cnt_q[2]) ? dc_left_ok : !dc_top_ok;
    logic [3:0] word_addr_s0, word_addr_s1_q;
    always_comb begin
        if (dc_job_q)
            word_addr_s0 = dc_chroma ? {1'b1, cnt_q[3], dc_left, dc_left ? cnt_q[2] : cnt_q[1]}
                                     : {1'b0, dc_left, cnt_q[1:0]};
        else
            word_addr_s0 = chr_job_q ? {1'b1, cnt_q[4], 1'b0, cnt_q[2]} : {2'b00, bj};
    end
    wire left_read = flat_s0 && (row_s0 == 2'd0);
    wire top_read  = (flat_s1_q && (row_s1_q == 2'd0)) || dc_s1_q;
    wire [3:0] left_addr = chr_job_q ? {1'b1, cnt_q[4], 1'b1, cnt_q[3]} : {2'b01, bi};
    wire [31:0] edge_word = edge_mem[left_read ? left_addr : word_addr_s1_q];

    logic [31:0] left_word_q, top_word_q;
    logic [5:0]  luma_addr_q;
    logic [4:0]  chroma_addr_q;
    always_ff @(posedge clk) begin
        word_addr_s1_q <= word_addr_s0;
        luma_addr_q <= {bi, row_s0, bj};
        chroma_addr_q <= {cnt_q[4:3], cnt_q[1:0], cnt_q[2]};
        if (left_read)
            left_word_q <= edge_word;
        if (dc_s1_q && !top_av_q && !left_av_q)
            top_word_q <= {4{8'd128}};
        else if (top_read)
            top_word_q <= edge_word;
    end
    assign src_raddr = luma_addr_q;

    // Form eight adjacent pair sums, each with a rounding bias of one. Phase B
    // starts above the block and repeats the last top sample. The other I4x4
    // phases start at the bottom left. I16 and chroma bypass these sums.
    logic [8:0] s_q [8];
    always_ff @(posedge clk) begin
        for (int i = 0; i < 8; i++) begin
            if (flat_s0)
                s_q[i] <= 9'd0;
            else
                s_q[i] <= {1'b0, (phase_s0 == PH_B) ? ring_q[i+5] : ring_q[i]} +
                          {1'b0, (phase_s0 == PH_B) ? ring_q[(i == 7) ? 12 : i+6] : ring_q[i+1]} +
                          9'd1;
        end
    end

    // ---- Stage 1. Prediction filters ----
    // Adding adjacent pair sums gives a 1:2:1 filter with a rounding bias of two.
    // UP takes the next sum and DOWN the preceding one, repeating the end sample
    // at the lower left. SAME doubles a pair sum for a two-sample average.
    // AUX supplies a scaled I16 or chroma value, or another pair for I4x4 DC.
    localparam logic [1:0] UP   = 2'd0;
    localparam logic [1:0] DOWN = 2'd1;
    localparam logic [1:0] SAME = 2'd2;
    localparam logic [1:0] AUX  = 2'd3;
    // The final three adders share a selector.
    logic [1:0] x_sel_s0 [5];
    logic [1:0] x_sel_q [5];
    always_comb begin
        case (phase_s0)
            PH_A: begin
                x_sel_s0 = '{default: row_s0[0] ? DOWN : UP};
                x_sel_s0[0] = SAME;
            end
            PH_B: begin
                x_sel_s0 = '{default: row_s0[0] ? UP : DOWN};
                x_sel_s0[0] = row_s0[0] ? UP : SAME;
                if (row_s0 == 2'd2)
                    x_sel_s0[2] = SAME;
            end
            default: begin
                case (row_s0)
                    2'd0:    x_sel_s0 = '{AUX,  DOWN, DOWN, DOWN, AUX};
                    2'd1:    x_sel_s0 = '{DOWN, DOWN, DOWN, UP,   UP};
                    2'd2:    x_sel_s0 = '{SAME, UP,   DOWN, DOWN, SAME};
                    default: x_sel_s0 = '{UP,   UP,   DOWN, UP,   DOWN};
                endcase
            end
        endcase
        if (flat_s0)
            x_sel_s0 = '{default: AUX};
    end
    always_ff @(posedge clk) x_sel_q <= x_sel_s0;

    function automatic logic [7:0] byte_of(input logic [31:0] word, input logic [1:0] sel);
        case (sel)
            2'd0:    byte_of = word[7:0];
            2'd1:    byte_of = word[15:8];
            2'd2:    byte_of = word[23:16];
            default: byte_of = word[31:24];
        endcase
    endfunction

    // DC storage starts at 15 for luma, then wraps to the four Cb and four Cr blocks.
    (* ram_style = "distributed" *) logic [7:0] dc_mem [0:15];
    logic [3:0] dc_waddr_q;
    wire  [3:0] dc_raddr = {1'b0, chroma_addr_q[4:3], chroma_addr_q[0]} | {4{!chr_s1_q}};
    wire  [7:0] flat_dc = dc_mem[dc_raddr];
    wire  [7:0] flat_left = byte_of(left_word_q, row_s1_q);

    logic [9:0] x_b [7];
    logic [9:0] x_sum [7];
    logic [9:0] x_aux [7];
    logic [8:0] x_down [7];
    always_comb begin
        x_aux = '{{1'b0, s_q[2]}, {flat_dc, 2'b00}, {flat_dc, 2'b00}, {flat_left, 2'b00},
                  {flat_left, 2'b00}, {1'b0, s_q[7]}, {1'b0, s_q[6]}};
        x_down = '{{ring_q[0], 1'b1}, s_q[0], s_q[1], s_q[2], s_q[3], s_q[4], s_q[5]};
        for (int i = 0; i < 7; i++) begin
            case (x_sel_q[(i > 4) ? 4 : i])
                UP:      x_b[i] = {1'b0, s_q[i+1]};
                DOWN:    x_b[i] = {1'b0, x_down[i]};
                SAME:    x_b[i] = {1'b0, s_q[i]};
                default: x_b[i] = x_aux[i];
            endcase
            x_sum[i] = {1'b0, s_q[i]} + x_b[i];
        end
    end

    // Group c repeats the left sample for horizontal prediction in phase B.
    // In phase C row zero, x_sum[0] and x_sum[5] each include four samples plus two.
    // Duplicate a lone edge before dividing by eight. With neither edge predict 128.
    logic [1:0]  dc4_sides_q;
    logic        dc4_none_q, dc4_row_q;
    logic [10:0] flat_a, flat_b, flat_sum;
    logic [7:0]  flat_c_q;
    always_ff @(posedge clk) begin
        dc4_row_q <= (phase_s0 == PH_C) && (row_s0 == 2'd0);
        dc4_sides_q <= (phase_s0 == PH_C) ? {avail_q[0], avail_q[2]} : 2'd0;
        dc4_none_q <= (phase_s0 == PH_C) && !avail_q[0] && !avail_q[2];
    end
    always_comb begin
        case (dc4_sides_q)
            2'd0:    flat_a = {ring_q[{2'b00, ~row_s1_q}], 3'b000};
            2'd2:    flat_a = {1'b0, x_sum[5]};
            default: flat_a = {1'b0, x_sum[0]};
        endcase
        case (dc4_sides_q)
            2'd0:    flat_b = 11'd0;
            2'd1:    flat_b = {1'b0, x_sum[0]};
            default: flat_b = {1'b0, x_sum[5]};
        endcase
        flat_sum = flat_a + flat_b;
    end

    logic [7:0]  x_q [7];
    logic [7:0]  x0_prev_q;
    logic [7:0]  p_q [8];          // two-sample filter at i
    logic [7:0]  l_q;              // sample L
    logic [31:0] srcn_q;
    always_ff @(posedge clk) begin
        for (int i = 0; i < 7; i++)
            x_q[i] <= x_sum[i][9:2];
        for (int i = 0; i < 8; i++)
            p_q[i] <= s_q[i][8:1];
        x0_prev_q <= x_q[0];
        l_q <= ring_q[0];
        if (dc4_none_q)
            flat_c_q <= 8'd128;
        else if (dc4_row_q || (phase_s1_q == PH_B))
            flat_c_q <= flat_sum[10:3];
        // Subtract zero during a rebuild or edge sum. Store the complement for the subtractor.
        if (rb_s1_q || dc_s1_q)
            srcn_q <= 32'hFFFF_FFFF;
        else
            srcn_q <= ~(chr_s1_q ? chroma_mem[chroma_addr_q] : src_rdata);
    end

    // ---- Stage 2. Route predictions and subtract the source ----
    // Group a selects a run of filtered samples. Group b needs a separate choice
    // per column. Group c takes the ring above, a repeated value or a complete edge word.
    logic [1:0] sel_a0_q, sel_a1_q, sel_a2_q, sel_c_q;
    logic [2:0] sel_b0_q, sel_b1_q, sel_b2_q;
    logic [3:0] sel_b3_q;
    logic [1:0] sel_a0, sel_a1, sel_a2;
    logic [2:0] sel_b0, sel_b1, sel_b2;
    logic [3:0] sel_b3;
    always_comb begin
        // Group b reads p_q and x_q in row order within each phase. L is the bottom
        // left sample. The prime selects the preceding row. I16 and chroma repeat DC.
        // Lane       A                        B                        C
        //   0    P[3] P[2] P[1] X[0]      X[0] X[0] P[1] X[1]      P[2] P[1] X[0]  L
        //   1    X[3] X[3] X[1] X[1]      P[1] X[1] X[2] X[2]      X[2] X[1] X[0]' L
        //   2    X[4] P[3] P[2] P[1]      P[2] X[2] P[3] X[3]      P[1] P[0] L     L
        //   3    X[5] X[4] X[2] X[2]      P[3] X[3] P[4] X[4]      X[1] X[0] L     L
        case ({phase_s1_q, row_s1_q})
            {PH_A, 2'd0}: {sel_a0, sel_b0, sel_b1, sel_b2, sel_b3} = {2'd1, 3'd3, 3'd3, 3'd6, 4'd5};
            {PH_A, 2'd1}: {sel_a0, sel_b0, sel_b1, sel_b2, sel_b3} = {2'd1, 3'd2, 3'd3, 3'd3, 4'd4};
            {PH_A, 2'd2}: {sel_a0, sel_b0, sel_b1, sel_b2, sel_b3} = {2'd0, 3'd1, 3'd1, 3'd2, 4'd2};
            {PH_A, 2'd3}: {sel_a0, sel_b0, sel_b1, sel_b2, sel_b3} = {2'd0, 3'd4, 3'd1, 3'd1, 4'd2};
            {PH_B, 2'd0}: {sel_a0, sel_b0, sel_b1, sel_b2, sel_b3} = {2'd0, 3'd4, 3'd0, 3'd2, 4'd6};
            {PH_B, 2'd1}: {sel_a0, sel_b0, sel_b1, sel_b2, sel_b3} = {2'd0, 3'd4, 3'd1, 3'd4, 4'd3};
            {PH_B, 2'd2}: {sel_a0, sel_b0, sel_b1, sel_b2, sel_b3} = {2'd1, 3'd1, 3'd2, 3'd3, 4'd7};
            {PH_B, 2'd3}: {sel_a0, sel_b0, sel_b1, sel_b2, sel_b3} = {2'd1, 3'd5, 3'd2, 3'd5, 4'd4};
            {PH_C, 2'd0}: {sel_a0, sel_b0, sel_b1, sel_b2, sel_b3} = {2'd2, 3'd2, 3'd2, 3'd1, 4'd1};
            {PH_C, 2'd1}: {sel_a0, sel_b0, sel_b1, sel_b2, sel_b3} = {2'd1, 3'd1, 3'd1, 3'd0, 4'd0};
            {PH_C, 2'd2}: {sel_a0, sel_b0, sel_b1, sel_b2, sel_b3} = {2'd1, 3'd4, 3'd4, 3'd7, 4'd8};
            default:      {sel_a0, sel_b0, sel_b1, sel_b2, sel_b3} = {2'd0, 3'd0, 3'd5, 3'd7, 4'd8};
        endcase
        sel_a1 = ({phase_s1_q, row_s1_q} == {PH_C, 2'd3}) ? 2'd1 : sel_a0;
        sel_a2 = sel_a1;
        if (flat_s1_q) begin
            {sel_a0, sel_a1, sel_a2} = {2'd1, 2'd1, 2'd0};
            {sel_b0, sel_b1, sel_b2, sel_b3} = {3'd5, 3'd1, 3'd4, 4'd2};
        end
    end
    always_ff @(posedge clk) begin
        {sel_a0_q, sel_a1_q, sel_a2_q} <= {sel_a0, sel_a1, sel_a2};
        {sel_b0_q, sel_b1_q, sel_b2_q, sel_b3_q} <= {sel_b0, sel_b1, sel_b2, sel_b3};
        sel_c_q <= (flat_s1_q || dc_s1_q) ? 2'd2 : (phase_s1_q == PH_A) ? 2'd0 : 2'd1;
    end

    logic [1:0] sel_a [4];
    logic [7:0] pred [3][4];
    always_comb begin
        sel_a = '{sel_a0_q, sel_a1_q, sel_a2_q, sel_a2_q};
        for (int j = 0; j < 4; j++) begin
            case (sel_a[j])
                2'd0:    pred[0][j] = x_q[j+1];
                2'd1:    pred[0][j] = x_q[j+3];
                default: pred[0][j] = p_q[j+4];
            endcase
            case (sel_c_q)
                2'd0:    pred[2][j] = ring_q[j+5];
                2'd1:    pred[2][j] = flat_c_q;
                default: pred[2][j] = top_word_q[8*j +: 8];
            endcase
        end
        case (sel_b0_q)
            3'd0:    pred[1][0] = l_q;
            3'd1:    pred[1][0] = p_q[1];
            3'd2:    pred[1][0] = p_q[2];
            3'd3:    pred[1][0] = p_q[3];
            3'd4:    pred[1][0] = x_q[0];
            default: pred[1][0] = x_q[1];
        endcase
        case (sel_b1_q)
            3'd0:    pred[1][1] = p_q[1];
            3'd1:    pred[1][1] = x_q[1];
            3'd2:    pred[1][1] = x_q[2];
            3'd3:    pred[1][1] = x_q[3];
            3'd4:    pred[1][1] = x0_prev_q;
            default: pred[1][1] = l_q;
        endcase
        case (sel_b2_q)
            3'd0:    pred[1][2] = p_q[0];
            3'd1:    pred[1][2] = p_q[1];
            3'd2:    pred[1][2] = p_q[2];
            3'd3:    pred[1][2] = p_q[3];
            3'd4:    pred[1][2] = x_q[2];
            3'd5:    pred[1][2] = x_q[3];
            3'd6:    pred[1][2] = x_q[4];
            default: pred[1][2] = l_q;
        endcase
        case (sel_b3_q)
            4'd0:    pred[1][3] = x_q[0];
            4'd1:    pred[1][3] = x_q[1];
            4'd2:    pred[1][3] = x_q[2];
            4'd3:    pred[1][3] = x_q[3];
            4'd4:    pred[1][3] = x_q[4];
            4'd5:    pred[1][3] = x_q[5];
            4'd6:    pred[1][3] = p_q[3];
            4'd7:    pred[1][3] = p_q[4];
            default: pred[1][3] = l_q;
        endcase
    end

    // Sign bit 8 distinguishes negative differences over the full range -255..255.
    logic [8:0] diff_q [3][4];
    always_ff @(posedge clk) begin
        for (int g = 0; g < 3; g++)
            for (int j = 0; j < 4; j++)
                diff_q[g][j] <= {1'b0, pred[g][j]} + {1'b1, srcn_q[8*j +: 8]} + 9'd1;
    end

    // ---- Stage 3. Rebuilt rows and partial SADs ----
    // Rebuilds subtract zero, so the selected group's low bytes are the prediction.
    // Starting the row counter at three lets the first incoming row wrap it to zero.
    assign regen_valid = rb_s3_q;
    assign regen_row_next = regen_row + {1'b0, rb_s2_q};
    always_ff @(posedge clk) begin
        if (rst) begin
            regen_row <= 2'd3;
        end else begin
            regen_row <= regen_row_next;
        end
    end
    always_comb begin
        for (int j = 0; j < 4; j++)
            regen_px[j] = (rb_group_q == 2'd0) ? diff_q[0][j][7:0] :
                          (rb_group_q == 2'd1) ? diff_q[1][j][7:0] : diff_q[2][j][7:0];
    end

    // To form absolute values, invert negative differences and add their sign bits.
    // The two pair adders and the row adder take three carries. Save the fourth for the accumulator.
    logic [8:0] pair_lo [3];
    logic [8:0] pair_hi [3];
    logic [9:0] row_sum_q [3];
    logic       row_carry_q [3];
    always_comb begin
        for (int g = 0; g < 3; g++) begin
            pair_lo[g] = {1'b0, diff_q[g][0][7:0] ^ {8{diff_q[g][0][8]}}} +
                         {1'b0, diff_q[g][1][7:0] ^ {8{diff_q[g][1][8]}}} +
                         {8'd0, diff_q[g][0][8]};
            pair_hi[g] = {1'b0, diff_q[g][2][7:0] ^ {8{diff_q[g][2][8]}}} +
                         {1'b0, diff_q[g][3][7:0] ^ {8{diff_q[g][3][8]}}} +
                         {8'd0, diff_q[g][2][8]};
        end
    end
    always_ff @(posedge clk) begin
        for (int g = 0; g < 3; g++) begin
            row_sum_q[g] <= {1'b0, pair_lo[g]} + {1'b0, pair_hi[g]} + {9'd0, diff_q[g][1][8]};
            row_carry_q[g] <= diff_q[g][3][8];
        end
    end

    // ---- Stage 4. Accumulation ----
    // Each I4x4 phase restarts the 12-bit sums (16 * 255 at most). The 16-bit sums
    // can cover all 256 luma samples or both chroma planes. For DC setup, group c
    // starts with half the divisor to round the mean of 32 luma or 8 chroma samples.
    logic [11:0] acc4_q [3];
    logic [15:0] acc16_q [3];
    logic [15:0] base [3];
    logic [15:0] sum [3];
    always_comb begin
        for (int g = 0; g < 3; g++) begin
            if (first_s4_q)
                base[g] = (g == 2 && dc_s4_q) ? (dc_waddr_q[3] ? 16'd16 : 16'd4) : 16'd0;
            else
                base[g] = wide_s4_q ? acc16_q[g] : {4'd0, acc4_q[g]};
            sum[g] = base[g] + {6'd0, row_sum_q[g]} + {15'd0, row_carry_q[g]};
        end
    end
    wire dc_we = wide_s4_q && dc_s4_q && last_s4_q;
    always_ff @(posedge clk) begin
        for (int g = 0; g < 3; g++) begin
            acc4_q[g] <= sum[g][11:0];
            if (wide_s4_q)
                acc16_q[g] <= sum[g];
        end
        if (rst || mb_accept)
            dc_waddr_q <= 4'd15;
        else if (dc_we)
            dc_waddr_q <= dc_waddr_q + 4'd1;
        if (dc_we)
            dc_mem[dc_waddr_q] <= dc_waddr_q[3] ? sum[2][12:5] : sum[2][10:3];
    end

    // ---- Stage 5. Mode selection ----
    // Compare the three sums one per clock, skipping modes with missing neighbours.
    // Start at all ones. Comparing {SAD, mode} gives ties to the lower mode number.
    // The I4x4 minimum spans three phases and the chroma minimum spans both planes.
    wire sums_ready = last_s4_q && (i4_s4_q || (wide_s4_q && !dc_s4_q && !mb_accept));
    wire search_i4 = sums_ready && i4_s4_q && (phase_s4_q == PH_A);
    logic [15:0] hold_q [3];
    logic        cmp_q, cmp_wide_q, cmp_chr_q;
    logic [1:0]  cmp_pos_q, cmp_phase_q;
    logic [15:0] min_sad_q;
    logic [3:0]  min_mode_q;
    logic        end_i4_q, end_i16_q, end_chr_q;
    // Save top, left and joint availability before a rebuild can replace the ring.
    logic        res_counted_q;
    logic [2:0]  res_avail_q;

    logic [3:0] cmp_mode;
    logic       cmp_ok;
    always_comb begin
        case (cmp_pos_q)
            2'd0: begin
                cmp_mode = cmp_wide_q ? 4'd1 : (cmp_phase_q == PH_A) ? 4'd4 :
                           (cmp_phase_q == PH_B) ? 4'd3 : 4'd5;
                cmp_ok = cmp_wide_q ? left_av_q :
                         (cmp_phase_q == PH_B) ? res_avail_q[0] : res_avail_q[2];
            end
            2'd1: begin
                cmp_mode = cmp_wide_q ? (cmp_chr_q ? 4'd0 : 4'd2) : 4'd6 + {2'd0, cmp_phase_q};
                cmp_ok = cmp_wide_q || ((cmp_phase_q == PH_A) ? res_avail_q[2] :
                                        (cmp_phase_q == PH_B) ? res_avail_q[0] : res_avail_q[1]);
            end
            default: begin
                cmp_mode = cmp_wide_q ? (cmp_chr_q ? 4'd2 : 4'd0) : {2'd0, cmp_phase_q};
                cmp_ok = cmp_wide_q ? top_av_q : (cmp_phase_q == PH_A) ? res_avail_q[0] :
                         (cmp_phase_q == PH_B) ? res_avail_q[1] : 1'b1;
            end
        endcase
    end
    wire cmp_take = cmp_q && cmp_ok && ({hold_q[0], cmp_mode} < {min_sad_q, min_mode_q});
    wire cmp_last = cmp_q && (cmp_pos_q == 2'd2);

    always_ff @(posedge clk) begin
        hold_q[0] <= sums_ready ? sum[0] : hold_q[1];
        hold_q[1] <= sums_ready ? sum[1] : hold_q[2];
        if (sums_ready) begin
            hold_q[2] <= sum[2];
            cmp_phase_q <= phase_s4_q;
            cmp_chr_q <= chr_s4_q;
        end
        if (search_i4)
            res_avail_q <= {avail_q[0] && avail_q[2] && avail_q[3], avail_q[2], avail_q[0]};
        if (search_i4 || (sums_ready && wide_s4_q))
            {min_sad_q, min_mode_q} <= 20'hF_FFFF;
        else if (cmp_take)
            {min_sad_q, min_mode_q} <= {hold_q[0], cmp_mode};
    end

    // ---- Results ----
    // Capture the block number and tag match during the first group of comparisons.
    // The next preview may start before the last comparison updates the winning mode.
    logic [15:0] preview_sum_q;
    logic [15:0] i16_min_q;
    assign inxn_preview_sum_q = {1'b0, preview_sum_q};
    assign i16_best_sad_q = {1'b0, i16_min_q};
    always_ff @(posedge clk) begin
        if (rst) begin
            cmp_q <= 1'b0;
            cmp_wide_q <= 1'b0;
            cmp_pos_q <= 2'd0;
            {end_i4_q, end_i16_q, end_chr_q} <= 3'd0;
            done <= 1'b0;
            done_blk <= 4'd0;
            mb_eval_done <= 1'b0;
            res_counted_q <= 1'b0;
            best_mode_q <= 4'd0;
            i16_best_q <= 2'd0;
            i16_min_q <= 16'd0;
            chroma_best_q <= 2'd0;
            preview_sum_q <= 16'd0;
        end else begin
            if (sums_ready) begin
                cmp_q <= 1'b1;
                cmp_wide_q <= wide_s4_q;
                cmp_pos_q <= 2'd0;
            end else if (cmp_q) begin
                cmp_q <= !cmp_last;
                cmp_pos_q <= cmp_pos_q + 2'd1;
            end
            if (search_i4) begin
                done_blk <= blk_q;
                res_counted_q <= counted_q;
            end

            end_i4_q <= cmp_last && !cmp_wide_q && (cmp_phase_q == PH_C);
            end_i16_q <= cmp_last && cmp_wide_q && !cmp_chr_q && !mb_accept;
            end_chr_q <= cmp_last && cmp_wide_q && cmp_chr_q && !mb_accept;
            done <= end_i4_q;
            mb_eval_done <= end_chr_q && !mb_accept;
            if (end_i4_q) begin
                best_mode_q <= min_mode_q;
                if (res_counted_q)
                    preview_sum_q <= preview_sum_q + min_sad_q;
            end
            if (end_i16_q && !mb_accept) begin
                i16_best_q <= min_mode_q[1:0];
                i16_min_q <= min_sad_q;
            end
            if (end_chr_q && !mb_accept)
                chroma_best_q <= min_mode_q[1:0];

            // Prevent a pending comparison or preview sum from contributing to another macroblock.
            if (mb_accept) begin
                if (cmp_wide_q && !sums_ready)
                    cmp_q <= 1'b0;
                res_counted_q <= 1'b0;
                preview_sum_q <= 16'd0;
            end
        end
    end

`ifndef SYNTHESIS
    // Check request timing, modes, tags, shared resources and the I4x4 SAD bound.
    always_ff @(posedge clk) begin
        if (!rst) begin
            if (mb_accept && blk_job_q)
                $fatal(1, "eval_lanes: macroblock start during block evaluation");
            if (accept && preview_mode && open_q && (mb_tag != tag_q))
                $fatal(1, "eval_lanes: preview with the tag of another macroblock");
            if (rb_accept && (regen_mode > 4'd8))
                $fatal(1, "eval_lanes: invalid I4x4 mode %0d for prediction", regen_mode);
            if (left_read && top_read)
                $fatal(1, "eval_lanes: two requests for the single edge read port");
            if ((accept || rb_accept) && (i4_s0 || rb_s0_q ||
                               ((i4_s1_q || rb_s1_q) && (phase_s1_q == PH_A))))
                $fatal(1, "eval_lanes: ring replaced while a prediction needs it");
            if (sums_ready && cmp_q)
                $fatal(1, "eval_lanes: sums arrived before the previous comparisons finished");
            if (i4_s4_q && (sum[0] > 16'd4080 || sum[1] > 16'd4080 || sum[2] > 16'd4080))
                $fatal(1, "eval_lanes: I4x4 SAD exceeds 4080");
            if (flat_s1_q && (dc_s2_q || dc_s3_q || dc_s4_q))
                $fatal(1, "eval_lanes: I16 or chroma prediction started before DC setup finished");
            if ((dc_job_q || dc_s1_q || dc_s2_q) && edge_we)
                $fatal(1, "eval_lanes: edge write overlaps DC setup");
        end
    end
`endif
endmodule
