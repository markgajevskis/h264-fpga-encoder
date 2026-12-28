// Copyright 2026 Mark Gajevskis
// SPDX-License-Identifier: Apache-2.0

// Supply the four planes on the filter's write schedule.
`default_nettype none
module subpel_planes_top (
    input  wire clk, rst, rg_valid,
    input  wire [1:0] rg_phase,
    input  wire [4:0] rg_row,
    input  wire [175:0] rg_bytes,
    input  wire pass_start, pass_final,
    input  wire signed [2:0] pass_x, pass_y,
    output wire ref_valid, ref_stage,
    output wire [5:0] ref_ord,
    output wire [1:0] ref_col,
    output wire [255:0] half_rows, quarter_avg,
    output wire [3:0] luma_we, luma_row,
    output wire [31:0] luma_data
);
    wire g_we, b_we, h_we, j_we;
    wire [4:0] g_row, b_row, h_row, j_row;
    wire [1:0] g_half, b_half, h_half, j_half;
    wire [39:0] g_data, b_data, h_data, j_data;

    subpel_filters filters (.*);
    subpel_planes planes (.*);
endmodule
`default_nettype wire
