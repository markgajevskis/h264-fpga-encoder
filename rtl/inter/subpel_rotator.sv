// Copyright 2026 Mark Gajevskis
// SPDX-License-Identifier: Apache-2.0

// Select 22 consecutive bytes starting at byte 13 + in_shift of a reference window row.
// The first clock selects a 37-byte span at a 16-byte boundary relative to byte 13.
// The second shifts by multiples of four bytes and then single bytes.
// Accept one row, shift and tag per valid clock. The result and tag are valid two clocks later.
// Neither end can stall. Use shifts 0..47. Bytes past 79 read as zero.
`default_nettype none

module subpel_rotator #(
    parameter int TAG_W = 1
) (
    input  wire               clk,
    input  wire               rst,
    // The shift must match the one that selected the shared columns in subpel_window.
    input  wire               in_valid,
    // Bytes 0..12 precede every possible starting position.
    /* verilator lint_off UNUSEDSIGNAL */
    input  wire [639:0]       in_row,
    /* verilator lint_on UNUSEDSIGNAL */
    input  wire [5:0]         in_shift,
    input  wire [TAG_W-1:0]   in_tag,
    // The first selected byte occupies bits 7..0.
    output logic              out_valid,
    output logic [175:0]      out_bytes,
    output logic [TAG_W-1:0]  out_tag
);
    (* keep = "true" *) logic rst_q;
    always_ff @(posedge clk) rst_q <= rst;

    // ---- Coarse selection ----
    // Keep 15 extra bytes for the remaining shift.
    wire [551:0] from13 = {16'd0, in_row[639:104]};      // window bytes 13 .. 81

    logic [295:0] stage1_c;
    always_comb begin
        unique case (in_shift[5:4])
            2'd0:    stage1_c = from13[0 +: 296];
            2'd1:    stage1_c = from13[128 +: 296];
            default: stage1_c = from13[256 +: 296];
        endcase
    end

    logic [295:0]     bytes_s1;
    logic [1:0]       b_s1, c_s1;
    logic             valid_s1;
    logic [TAG_W-1:0] tag_s1;

    always_ff @(posedge clk) begin
        if (rst_q) begin
            bytes_s1 <= '0;
            b_s1 <= '0;
            c_s1 <= '0;
            valid_s1 <= 1'b0;
            tag_s1 <= '0;
        end else begin
            bytes_s1 <= stage1_c;
            b_s1 <= in_shift[3:2];
            c_s1 <= in_shift[1:0];
            valid_s1 <= in_valid;
            tag_s1 <= in_tag;
        end
    end

    // ---- Fine selection ----
    // After the four-byte steps only three spare bytes are needed.
    logic [199:0] stage2_c;
    logic [175:0] stage3_c;
    always_comb begin
        unique case (b_s1)
            2'd0:    stage2_c = bytes_s1[0 +: 200];
            2'd1:    stage2_c = bytes_s1[32 +: 200];
            2'd2:    stage2_c = bytes_s1[64 +: 200];
            default: stage2_c = bytes_s1[96 +: 200];
        endcase
        unique case (c_s1)
            2'd0:    stage3_c = stage2_c[0 +: 176];
            2'd1:    stage3_c = stage2_c[8 +: 176];
            2'd2:    stage3_c = stage2_c[16 +: 176];
            default: stage3_c = stage2_c[24 +: 176];
        endcase
    end

    always_ff @(posedge clk) begin
        if (rst_q) begin
            out_bytes <= '0;
            out_valid <= 1'b0;
            out_tag <= '0;
        end else begin
            out_bytes <= stage3_c;
            out_valid <= valid_s1;
            out_tag <= tag_s1;
        end
    end

`ifndef SYNTHESIS
    // The coarse selection covers no larger shift.
    always_ff @(posedge clk) begin
        if (!rst && !rst_q && in_valid && in_shift > 6'd47)
            $fatal(1, "subpel_rotator: shift %0d outside 0..47", in_shift);
    end
`endif
endmodule

`default_nettype wire
