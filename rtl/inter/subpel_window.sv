// Copyright 2026 Mark Gajevskis
// SPDX-License-Identifier: Apache-2.0

// Hold the reference window and supply one selected span of a row per clock.
// Luma rows -7..22 occupy addresses 0..29. Cb and Cr rows -3..10 occupy 32..45 and 48..61.
// A row has five 16-byte columns. Luma uses bytes 13..66, chroma only the middle three columns.
// Columns 1 and 3 share read ports. Only the span selected by the shift and the extra samples
// for the coarse search are meaningful on the row bus.
//
// A request at q selects memory at q+1 and returns data and tag at q+2. Fill the needed bytes
// by the end of q. At q+1 avoid writes to the same row in column 1 for shifts 0..18 or column 3
// for shifts 14 and above. There is no wait signal on either port.
// Clear cancels the current write and both read stages without erasing memory.
`default_nettype none

module subpel_window #(
    // At least six bits, for the shift.
    parameter int TAG_W = 21
) (
    input  wire               clk,
    input  wire               rst,
    // Clear at the start of a search. Reset is registered locally.
    input  wire               clear,
    // Write one beat at the selected row and column (0..4).
    input  wire               wr_en,
    input  wire [5:0]         wr_addr,
    input  wire [2:0]         wr_col,
    input  wire [127:0]       wr_data,
    // Bits 5..0 of the tag give the byte offset from window byte 13.
    input  wire               rd_en,
    input  wire [5:0]         rd_addr,
    input  wire [TAG_W-1:0]   rd_tag,
    // Byte zero occupies the low eight bits. Data holds between valid responses.
    output logic              rd_valid,
    output logic [639:0]      rd_data,
    output logic [TAG_W-1:0]  rd_tag_out
);
    if (TAG_W < 6) begin : g_tag
        $fatal(1, "subpel_window: TAG_W is %0d, but the shift needs six bits", TAG_W);
    end

    (* keep = "true" *) logic rst_q;
    always_ff @(posedge clk) rst_q <= rst;

    // ---- Read request ----
    // Each column has a local copy of the row address.
    (* keep = "true" *) logic [5:0] addr_s1 [5];
    logic             en_s1;
    logic [TAG_W-1:0] tag_s1;
    wire              rd_go = en_s1 && !clear;
    wire              wr_go = wr_en && !rst_q && !clear;

    always_ff @(posedge clk) begin
        if (rst_q) begin
            for (int c = 0; c < 5; c++) addr_s1[c] <= '0;
            en_s1 <= 1'b0;
            tag_s1 <= '0;
        end else begin
            for (int c = 0; c < 5; c++) addr_s1[c] <= rd_addr;
            en_s1 <= rd_en && !clear;
            tag_s1 <= rd_tag;
        end
    end

    // ---- Centre column ----
    // Every row stores all 16 bytes of column 2.
    (* ram_style = "distributed" *) logic [127:0] mem_c2 [64];
    always_ff @(posedge clk) begin
        if (wr_go && wr_col == 3'd2) mem_c2[wr_addr] <= wr_data;
    end
    always_ff @(posedge clk) begin
        if (rst_q) rd_data[256 +: 128] <= '0;
        else if (rd_go) rd_data[256 +: 128] <= mem_c2[addr_s1[2]];
    end

    // ---- Shared columns ----
    // A 22-byte span cannot touch both bytes 16..23 and 48..55, or both 24..31 and 56..63.
    // Switch the low half at shift 12 and the high half at 20, in the gaps between uses.
    // Drive both positions with the selected half. Shift 27 also exposes bytes 48, 50, ..., 62.
    for (genvar h = 0; h < 2; h++) begin : g_half
        (* ram_style = "block" *) logic [63:0] mem [0:127];
        wire high_col = tag_s1[5:2] >= (h == 0 ? 4'd3 : 4'd5);
        wire [6:0] raddr = {high_col, addr_s1[1 + 2*h]};
        logic [63:0] data_q;
        always_ff @(posedge clk) begin
            if (wr_go && (wr_col == 3'd1 || wr_col == 3'd3))
                mem[{wr_col[1], wr_addr}] <= wr_data[64*h +: 64];
        end
        always_ff @(posedge clk) begin
            if (rst_q) data_q <= '0;
            else if (rd_go) data_q <= mem[raddr];
        end
        assign rd_data[128 + 64*h +: 64] = data_q;
        assign rd_data[384 + 64*h +: 64] = data_q;
    end

    // ---- Luma edges ----
    // Store just three bytes per end. Chroma reads ignore these positions, so five row bits suffice.
    (* ram_style = "distributed" *) logic [23:0] mem_c0 [32];
    (* ram_style = "distributed" *) logic [23:0] mem_c4 [32];
    always_ff @(posedge clk) begin
        if (wr_go && wr_col == 3'd0) mem_c0[wr_addr[4:0]] <= wr_data[127:104];
        if (wr_go && wr_col == 3'd4) mem_c4[wr_addr[4:0]] <= wr_data[23:0];
    end
    always_ff @(posedge clk) begin
        if (rst_q) begin
            rd_data[127:0]   <= '0;
            rd_data[639:512] <= '0;
        end else if (rd_go) begin
            rd_data[127:0]   <= {mem_c0[addr_s1[0][4:0]], 104'd0};
            rd_data[639:512] <= {104'd0, mem_c4[addr_s1[4][4:0]]};
        end
    end

    always_ff @(posedge clk) begin
        if (rst_q) begin
            rd_valid <= 1'b0;
            rd_tag_out <= '0;
        end else begin
            rd_valid <= rd_go;
            rd_tag_out <= tag_s1;
        end
    end

`ifndef SYNTHESIS
    // Check for writes overlapping the requested span in shared columns and for invalid write columns.
    always_ff @(posedge clk) begin
        if (rd_go && wr_go && wr_addr == addr_s1[0] &&
            ((wr_col == 3'd1 && tag_s1[5:0] <= 6'd18) ||
             (wr_col == 3'd3 && tag_s1[5:0] >= 6'd14)))
            $fatal(1, "subpel_window: paired read/write overlap at row %0d column %0d shift %0d",
                   wr_addr, wr_col, tag_s1[5:0]);
    end

    always_ff @(posedge clk)
        if (!rst && !rst_q && wr_en && wr_col > 3'd4)
            $fatal(1, "subpel_window: invalid write column %0d", wr_col);
`endif
endmodule

`default_nettype wire
