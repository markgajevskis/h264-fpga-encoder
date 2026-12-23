// Copyright 2026 Mark Gajevskis
// SPDX-License-Identifier: Apache-2.0

// row_context stores reconstructed bottom edges, coefficient counts and modes for the row below.
// Each memory accepts a read and an enabled write on the rising edge. Reads take one clock
// and return the prior word on an address match. The caller ignores unavailable neighbours
// because the memories have no reset.

module row_context #(
    parameter int W_MBS = 80,
    localparam int EDGE_AW = ($clog2(4 * W_MBS) > 1) ? $clog2(4 * W_MBS) : 1,
    localparam int NCM_AW  = ($clog2(10 * W_MBS) > 1) ? $clog2(10 * W_MBS) : 1
) (
    input  logic clk,

    // The tail writes four Y words and two words per chroma plane for each macroblock.
    input  logic                edge_y_we,
    input  logic [EDGE_AW-1:0]  edge_y_waddr,
    input  logic [31:0]         edge_y_wdata,
    input  logic                edge_c_we,
    input  logic [EDGE_AW-1:0]  edge_c_waddr,
    input  logic [31:0]         edge_c_wdata,

    // The front reads the row above. Cb occupies the low half of chroma memory and Cr the high half.
    input  logic [EDGE_AW-1:0]  edge_y_raddr,
    output logic [31:0]         edge_y_rdata,
    input  logic [EDGE_AW-1:0]  edge_c_raddr,
    output logic [31:0]         edge_c_rdata,

    // Eight count bytes per column across the row, followed by two packed mode bytes per column.
    input  logic                ncm_we,
    input  logic [NCM_AW-1:0]   ncm_waddr,
    input  logic [7:0]          ncm_wdata,
    input  logic [NCM_AW-1:0]   ncm_raddr,
    output logic [7:0]          ncm_rdata
);

    logic [31:0] edge_y_mem [0:4 * W_MBS-1];
    logic [31:0] edge_c_mem [0:4 * W_MBS-1];
    logic [7:0]  ncm_mem    [0:10 * W_MBS-1];

    always_ff @(posedge clk) begin
        edge_y_rdata <= edge_y_mem[edge_y_raddr];
        if (edge_y_we)
            edge_y_mem[edge_y_waddr] <= edge_y_wdata;
    end

    always_ff @(posedge clk) begin
        edge_c_rdata <= edge_c_mem[edge_c_raddr];
        if (edge_c_we)
            edge_c_mem[edge_c_waddr] <= edge_c_wdata;
    end

    always_ff @(posedge clk) begin
        ncm_rdata <= ncm_mem[ncm_raddr];
        if (ncm_we)
            ncm_mem[ncm_waddr] <= ncm_wdata;
    end

endmodule
