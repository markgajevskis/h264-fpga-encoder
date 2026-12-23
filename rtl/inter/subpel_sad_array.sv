// Copyright 2026 Mark Gajevskis
// SPDX-License-Identifier: Apache-2.0

// Compute luma SADs for the coarse search, full comparisons and both refinement steps.
// The coarse search compares even rows and columns for eight adjacent offsets in parallel.
// A ninth group covers dx = 16 in the last batch of each vertical offset. Full comparisons
// use groups 0 and 1 for even and odd columns of one vector. Refinement uses four lanes
// in each of eight groups for the eight neighbours of the centre.
//
// Send rows in order for one batch or vector at a time. A whole-sample command at x uses
// the rotated row at x+2. Keep that clock free of refinement beats. Each refinement step
// takes beats 0..63 in order, four per row. The array requests the source row one clock
// before use. There is no ready signal. Clear cancels pending commands and results.
//
// From operand selection, differences take one clock, pair sums two, group sums three and
// accumulation four. A command for the last row at x gives coarse SADs at x+6 or a full SAD at x+7.
// Refinement SADs follow beat 63 by four clocks.
`default_nettype none

module subpel_sad_array #(
    localparam int LN = 4,
    localparam int OW = 6,  // ordinal bits
    localparam int HW = 256
) (
    input  wire           clk,
    input  wire           rst,
    // Clear at the start of each macroblock.
    input  wire           clear,
    // Coarse rows 0..7 of a batch or full rows 0..15 of a vector.
    input  wire           cmd_valid,
    input  wire           cmd_full,
    input  wire  [3:0]    cmd_row,
    input  wire  [5:0]    cmd_index,
    // Window bytes 48, 50, ..., 62 accompany the command. rot_bytes follows two clocks later.
    input  wire  [63:0]   win_side,
    input  wire  [175:0]  rot_bytes,
    // Stage 0 uses half samples and stage 1 complemented quarter samples, four bytes per group.
    input  wire           hq_valid,
    input  wire           hq_stage,
    input  wire  [OW-1:0] hq_ordinal,
    input  wire  [1:0]    hq_col,           // Word column, which may run right to left.
    input  wire  [HW-1:0] half_rows,
    input  wire  [64*LN-1:0] quarter_avg,
    // The source store returns 16 samples and their validity one clock after the row address.
    output logic [3:0]    src_rd_row,
    input  wire  [127:0]  src_row,
    input  wire           src_ok,
    // Nine 14-bit SADs, group 0 in the low bits. Each covers 64 samples (maximum 16320).
    output logic          dec_valid,
    output logic [5:0]    dec_batch,
    output logic [125:0]  dec_sads,
    // Full 16x16 SAD and vector index.
    output logic          full_valid,
    output logic [3:0]    full_index,
    output logic [16:0]   full_sad,
    // Eight 17-bit SADs and the refinement step they belong to.
    output logic          ref_valid,
    output logic          ref_stage,
    output logic [135:0]  ref_sads
);

    localparam logic [1:0] K_DEC = 2'd0, K_FULL = 2'd1, K_HALF = 2'd2, K_QUARTER = 2'd3;

    (* keep = "true" *) logic rst_q;
    always_ff @(posedge clk) rst_q <= rst;

    // ---- Command alignment ----
    // Delay the whole-sample command and the extra eight samples to match the rotator.
    logic       cmd_v_s1, full_s1, cmd_v_s2, full_s2;
    logic [3:0] row_s1, row_s2;
    logic [5:0] index_s1, index_s2;
    logic [63:0] side_s1, side_s2;
    logic [3:0] ref_next_row_q;     // the refinement's next source row
    wire  [3:0] ref_row_c;

    always_ff @(posedge clk) begin
        if (rst_q || clear) begin
            cmd_v_s1 <= 1'b0;
            cmd_v_s2 <= 1'b0;
            full_s1 <= 1'b0;
            full_s2 <= 1'b0;
            row_s1 <= '0;
            row_s2 <= '0;
            index_s1 <= '0;
            index_s2 <= '0;
            side_s1 <= '0;
            side_s2 <= '0;
            ref_next_row_q <= '0;
        end else begin
            cmd_v_s1 <= cmd_valid;
            full_s1 <= cmd_full;
            row_s1 <= cmd_row;
            index_s1 <= cmd_index;
            side_s1 <= win_side;
            cmd_v_s2 <= cmd_v_s1;
            full_s2 <= full_s1;
            row_s2 <= row_s1;
            index_s2 <= index_s1;
            side_s2 <= side_s1;
            if (hq_valid) ref_next_row_q <= ref_row_c;
        end
    end

    // Request the next refinement row during this beat. Repeat the request during gaps.
    assign ref_row_c = 4'((int'(hq_ordinal) + 1) >> 2);

    always_comb begin
        if (cmd_v_s1) src_rd_row = full_s1 ? row_s1 : {row_s1[2:0], 1'b0};
        else if (hq_valid) src_rd_row = ref_row_c;
        else src_rd_row = ref_next_row_q;
    end

    // ---- Operand selection ----
    // The first row or beat starts a fresh sum. The last marks the result for output.
    wire        whole = cmd_v_s2;
    wire        v_c = cmd_v_s2 || hq_valid;
    wire [1:0]  kind_c = cmd_v_s2 ? (full_s2 ? K_FULL : K_DEC) : (hq_stage ? K_QUARTER : K_HALF);
    wire        first_c = cmd_v_s2 ? (row_s2 == 4'd0) : (hq_ordinal == '0);
    wire        last_c = cmd_v_s2 ? (row_s2 == (full_s2 ? 4'd15 : 4'd7)) : (&hq_ordinal);

    logic [16:0] acc_q [9];
    logic        v_s5, first_s5;
    logic [1:0]  kind_s3;

    // ---- Packed differences ----
    // For source S and reference R, S + (255-R) gives carry p = (S > R) and low byte d.
    // The magnitude is (p ? d : ~d) + p. Keep each sum in nine bits and distribute the
    // correction bits p across the following adders.
    logic [7:0] src_c [2][8];               // Only group 1 needs a separate source for odd columns.
    always_comb
        for (int a = 0; a < 8; a++) begin
            src_c[0][a] = src_row[8*(2*a) +: 8];
            src_c[1][a] = full_s2 ? src_row[8*(2*a + 1) +: 8] : src_row[8*(2*a) +: 8];
            if (a < 4 && !whole) begin
                src_c[0][a] = src_row[8*(4*int'(hq_col) + a) +: 8];
                src_c[1][a] = src_row[8*(4*int'(hq_col) + a) +: 8];
            end
        end

    for (genvar g = 0; g < 9; g++) begin : g_group
        logic [7:0][8:0] s_c, r_c, d_c, d_q;    // Each lane stores {p, d}.
        for (genvar a = 0; a < 8; a++) begin : g_lane
            logic [7:0] ref_c;
            if (g == 8) begin : g_side
                assign ref_c = side_s2[8*a +: 8];
            end else if (a >= 4) begin : g_upper
                assign ref_c = rot_bytes[8*(g + 2*a) +: 8];
            end else begin : g_lower
                assign ref_c = whole ? rot_bytes[8*(g + 2*a) +: 8] :
                               hq_stage ? ~quarter_avg[8*(4*g + a) +: 8] : half_rows[8*(4*g + a) +: 8];
            end
            assign s_c[a] = {1'b0, src_c[g == 1 ? 1 : 0][a]};
            assign r_c[a] = {1'b0, ~ref_c};
        end
        assign d_c = s_c + r_c;

        // Put the even lane's correction in both low bits. Their sum supplies the carry
        // into this pair and leaves the low bit free for the preceding pair's carry out.
        logic [3:0][8:0] even_c, odd_c;
        logic [36:0]     two_c;
        logic [8:0]      two_q [4];
        logic [3:0]      odd_p_q;               // Pending corrections for odd lanes.
        always_comb
            for (int i = 0; i < 4; i++) begin
                even_c[i] = {d_q[2*i][7:0] ^ {8{!d_q[2*i][8]}}, d_q[2*i][8]};
                odd_c[i]  = {d_q[2*i + 1][7:0] ^ {8{!d_q[2*i + 1][8]}}, d_q[2*i][8]};
            end
        assign two_c = {1'b0, even_c} + {1'b0, odd_c};

        // Apply corrections from lanes 1 and 3 here, lane 5 in the group sum and lane 7
        // at the accumulator. Refinement zeros both upper pairs and their corrections.
        logic [21:0] four_c;
        logic [10:0] eight_q;
        logic        p7_q;
        assign four_c = {1'b0, two_q[2], odd_p_q[1], 1'b0, two_q[0], odd_p_q[0]}
                      + {1'b0, two_q[3], odd_p_q[1], 1'b0, two_q[1], odd_p_q[0]};

        always_ff @(posedge clk) begin
            d_q <= d_c;
            for (int i = 0; i < 4; i++) begin
                if (i >= 2 && kind_s3[1]) begin
                    two_q[i] <= '0;
                    odd_p_q[i] <= 1'b0;
                end else begin
                    two_q[i] <= two_c[9*i + 1 +: 9];
                    odd_p_q[i] <= d_q[2*i + 1][8];
                end
            end
            eight_q <= {1'b0, four_c[1 +: 10]} + {1'b0, four_c[12 +: 10]} + 11'(odd_p_q[2]);
            p7_q <= odd_p_q[3];
            if (rst_q) acc_q[g] <= '0;
            else if (v_s5) acc_q[g] <= (first_s5 ? 17'd0 : acc_q[g]) + 17'(eight_q) + 17'(p7_q);
        end
    end

    // ---- Accumulator control ----
    // Carry the index and row boundaries through the three arithmetic stages.
    logic       v_s3, v_s4;
    logic [1:0] kind_s4, kind_s5;
    logic       first_s3, first_s4;
    logic       last_s3, last_s4, last_s5;
    logic [5:0] index_s3, index_s4, index_s5;

    always_ff @(posedge clk) begin
        if (rst_q || clear) begin
            {v_s3, v_s4, v_s5} <= '0;
            {kind_s3, kind_s4, kind_s5} <= '0;
            {first_s3, first_s4, first_s5} <= '0;
            {last_s3, last_s4, last_s5} <= '0;
            {index_s3, index_s4, index_s5} <= '0;
        end else begin
            v_s3 <= v_c;
            kind_s3 <= kind_c;
            first_s3 <= first_c;
            last_s3 <= last_c;
            index_s3 <= index_s2;
            v_s4 <= v_s3;
            kind_s4 <= kind_s3;
            first_s4 <= first_s3;
            last_s4 <= last_s3;
            index_s4 <= index_s3;
            v_s5 <= v_s4;
            kind_s5 <= kind_s4;
            first_s5 <= first_s4;
            last_s5 <= last_s4;
            index_s5 <= index_s4;
        end
    end

    // ---- Results ----
    // Only the full comparison needs an extra clock to combine two groups.
    logic       full_pend_q;
    logic [3:0] full_index_q;

    always_ff @(posedge clk) begin
        if (rst_q || clear) begin
            dec_valid <= 1'b0;
            dec_batch <= '0;
            full_pend_q <= 1'b0;
            full_index_q <= '0;
            full_valid <= 1'b0;
            full_index <= '0;
            full_sad <= '0;
            ref_valid <= 1'b0;
            ref_stage <= 1'b0;
        end else begin
            dec_valid <= v_s5 && last_s5 && kind_s5 == K_DEC;
            dec_batch <= index_s5;
            full_pend_q <= v_s5 && last_s5 && kind_s5 == K_FULL;
            full_index_q <= index_s5[3:0];
            full_valid <= full_pend_q;
            full_index <= full_index_q;
            if (full_pend_q) full_sad <= acc_q[0] + acc_q[1];
            ref_valid <= v_s5 && last_s5 && kind_s5[1];
            ref_stage <= kind_s5 == K_QUARTER;
        end
    end

    logic [111:0] grp_sads;
    for (genvar g = 0; g < 8; g++) begin : g_emit
        assign grp_sads[14*g +: 14] = acc_q[g][13:0];
        assign ref_sads[17*g +: 17] = acc_q[g];
    end
    assign dec_sads = {acc_q[8][13:0], grp_sads};

`ifndef SYNTHESIS
    // Check source validity, competing operands and the bound on each coarse SAD.
    always_ff @(posedge clk)
        if (!(rst || rst_q || clear)) begin
            if (v_c && !src_ok)
                $fatal(1, "subpel_sad_array: source row of an invalid buffer used");
            if (cmd_v_s2 && hq_valid)
                $fatal(1, "subpel_sad_array: a whole-sample row and a refinement operand in one clock");
            if (dec_valid)
                for (int g = 0; g < 9; g++)
                    if (acc_q[g] > 17'd16320)
                        $fatal(1, "subpel_sad_array: coarse SAD %0d exceeds 16320", acc_q[g]);
        end
`endif
endmodule

`default_nettype wire
