// Copyright 2026 Mark Gajevskis
// SPDX-License-Identifier: Apache-2.0

// Predict both chroma blocks at the final motion vector by bilinear interpolation.
// Supply rows 0..8 for each half in order, Cb left, Cb right, Cr left, Cr right.
// Each valid beat supplies five adjacent samples for four lanes. Gaps hold the row history.
// Keep the fractions constant for the pass. There is no ready signal.
// Row 0 starts a pair. Each row k from 1 to 8 produces one word for row k-1 two clocks later.
// Thus 36 input beats produce 32 writes. Each vertical pair belongs to the same half.

`default_nettype none

(* use_dsp = "no" *)
module subpel_chroma #(
    localparam int LN = 4
) (
    input  wire           clk,
    input  wire           rst,
    // The low three vector bits give fractions in eighths of a chroma sample.
    input  wire  [2:0]    frac_x,
    input  wire  [2:0]    frac_y,
    // Byte zero is the first sample of the selected half.
    input  wire           in_valid,
    input  wire           in_plane,
    input  wire           in_half,
    input  wire  [3:0]    in_row,
    input  wire  [39:0]   in_bytes,
    // The enable selects the half of the plane.
    output logic [1:0]    chroma_we,
    output logic          chroma_plane,
    output logic [2:0]    chroma_row,
    output logic [31:0]   chroma_data
);

    (* keep = "true" *) logic rst_q;
    always_ff @(posedge clk) rst_q <= rst;

    // ---- Horizontal interpolation ----
    // Select m[i] = b for a set fraction bit and a otherwise. Then a + m[0] + 2*m[1] + 4*m[2]
    // equals (8-f)*a + f*b. Bias each row by 4 so the vertical weights supply the rounding term 32.
    logic [7:0]         pix [LN + 1];
    logic [10:0]        hsum [LN];     // Biased sum ranges from 4 to 2044.
    always_comb for (int i = 0; i < LN + 1; i++) pix[i] = in_bytes[8*i +: 8];
    // Pack four additions into each adder. Save the low bit after each of the first two sums.
    // Two ones below each final sum supply a carry of one (weight 4) on a valid beat.
    // The resulting nine bits hold at most 511, so adjacent lanes are independent.
    logic [LN-1:0][8:0] a1, b1, a2, b2, a3, b3;
    (* keep = "true" *) logic [LN-1:0][8:0] h1, h2;
    logic [9*LN:0] h3;
    assign h1 = a1 + b1;
    assign h2 = a2 + b2;
    assign h3 = {1'b0, a3} + {1'b0, b3};
    for (genvar x = 0; x < LN; x++) begin : g_lane
        assign a1[x] = {1'b0, pix[x]};
        assign b1[x] = {1'b0, frac_x[0] ? pix[x + 1] : pix[x]};
        assign a2[x] = {1'b0, h1[x][8:1]};
        assign b2[x] = {1'b0, frac_x[1] ? pix[x + 1] : pix[x]};
        assign a3[x] = {h2[x][8:1], in_valid};
        assign b3[x] = {frac_x[2] ? pix[x + 1] : pix[x], in_valid && !rst_q};
        assign hsum[x] = {h3[9*x + 1 +: 9], h2[x][0], h1[x][0]};
    end

    logic [10:0] hcur_q [LN], hprev_q [LN];
    logic        s1_valid_q, s1_plane_q, s1_half_q;
    logic [2:0]  s1_row_q, s1_fy_q;

    // ---- Vertical interpolation ----
    // Weight adjacent rows using frac_y. Preserve all low bits until division by 64.
    logic [13:0]        vsum [LN];     // at most 64 * 255 + 32 = 16,352
    (* keep = "true" *) logic [11:0] v1 [LN];
    (* keep = "true" *) logic [12:0] v2 [LN];
    always_comb
        for (int x = 0; x < LN; x++) begin
            v1[x] = {1'b0, hprev_q[x]} + {1'b0, s1_fy_q[0] ? hcur_q[x] : hprev_q[x]};
            v2[x] = {1'b0, v1[x]} + {1'b0, s1_fy_q[1] ? hcur_q[x] : hprev_q[x], 1'b0};
            vsum[x] = {{1'b0, v2[x][12:2]} + {1'b0, s1_fy_q[2] ? hcur_q[x] : hprev_q[x]}, v2[x][1:0]};
        end

    always_ff @(posedge clk) begin
        if (rst_q) begin
            for (int x = 0; x < LN; x++) begin
                hcur_q[x]  <= 11'd0;
                hprev_q[x] <= 11'd0;
            end
            s1_valid_q   <= 1'b0;
            s1_plane_q   <= 1'b0;
            s1_half_q    <= 1'b0;
            s1_row_q     <= 3'd0;
            s1_fy_q      <= 3'd0;
            chroma_we    <= 2'b00;
            chroma_plane <= 1'b0;
            chroma_row   <= 3'd0;
            chroma_data  <= 32'd0;
        end else begin
            if (in_valid) begin
                for (int x = 0; x < LN; x++) begin
                    hcur_q[x]  <= hsum[x];
                    hprev_q[x] <= hcur_q[x];
                end
            end
            // Row zero loads the first horizontal sum of each half without writing a prediction.
            s1_valid_q <= in_valid && in_row != 4'd0;
            s1_plane_q <= in_plane;
            s1_half_q  <= in_half;
            s1_row_q   <= 3'(in_row - 4'd1);
            s1_fy_q    <= frac_y;
            chroma_we    <= !s1_valid_q ? 2'b00 : {s1_half_q, !s1_half_q};
            chroma_plane <= s1_plane_q;
            chroma_row   <= s1_row_q;
            for (int x = 0; x < LN; x++) chroma_data[8*x +: 8] <= vsum[x][13:6];
        end
    end

`ifndef SYNTHESIS
    // Check the row index of each input beat.
    always_ff @(posedge clk)
        if (!(rst || rst_q) && in_valid && in_row > 4'd8)
            $fatal(1, "subpel_chroma: input row %0d beyond 8", in_row);
`endif
endmodule

`default_nettype wire
