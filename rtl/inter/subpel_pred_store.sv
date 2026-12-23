// Copyright 2026 Mark Gajevskis
// SPDX-License-Identifier: Apache-2.0

// Store two macroblocks of inter prediction for replay by the core.
// Separate luma and chroma memories each accept one four-sample word per clock. Set at most one
// enable bit per memory to select the word column.
// The write address puts rows of each 4x4 block together in the block order of the standard.
// Reads run every clock. Data follows the address by one clock. A simultaneous read and write
// of one word returns its contents before the write. Registered reset clears only the read output.

`default_nettype none

module subpel_pred_store (
    input  wire           clk,
    input  wire           rst,
    // Both writes use this slot. Luma has four word columns per row.
    input  wire           wr_slot,
    input  wire  [3:0]    luma_we,
    input  wire  [3:0]    luma_row,
    input  wire  [31:0]   luma_data,
    // Each chroma plane has two word columns per row (plane 0 for Cb, 1 for Cr).
    input  wire  [1:0]    chroma_we,
    input  wire           chroma_plane,
    input  wire  [2:0]    chroma_row,
    input  wire  [31:0]   chroma_data,
    // Address {slot, word}. Use words 0..63 for Y, 64..79 for Cb and 80..95 for Cr.
    input  wire  [7:0]    pred_rd_addr,
    output logic [31:0]   pred_rd_data
);

    (* keep = "true" *) logic rst_q;
    always_ff @(posedge clk) rst_q <= rst;

    logic [6:0] rd_word;
    logic [31:0] rd_data;
    assign rd_word    = pred_rd_addr[6:0];
    wire [1:0] luma_w = {luma_we[3] || luma_we[2], luma_we[3] || luma_we[1]};
    (* ram_style = "distributed" *) logic [31:0] luma_mem [128];
    (* ram_style = "distributed" *) logic [31:0] chroma_mem [64];
    always_ff @(posedge clk) begin
        if (luma_we != 4'd0)
            luma_mem[{wr_slot, luma_row[3], luma_w[1], luma_row[2], luma_w[0], luma_row[1:0]}] <= luma_data;
        if (chroma_we != 2'd0)
            chroma_mem[{wr_slot, chroma_plane, chroma_row[2], chroma_we[1], chroma_row[1:0]}] <= chroma_data;
    end
    assign rd_data = rd_word[6] ? chroma_mem[{pred_rd_addr[7], rd_word[4:0]}]
                                : luma_mem[{pred_rd_addr[7], rd_word[5:0]}];
`ifndef SYNTHESIS
    // Check that each write selects at most one column.
    always_ff @(posedge clk)
        if (!rst && !rst_q && ($countones(luma_we) > 1 || $countones(chroma_we) > 1))
            $fatal(1, "subpel_pred_store: multiple write columns selected (luma %b, chroma %b)",
                   luma_we, chroma_we);
`endif

    always_ff @(posedge clk) begin
        if (rst_q) pred_rd_data <= 32'd0;
        else       pred_rd_data <= rd_data;
    end
endmodule

`default_nettype wire
