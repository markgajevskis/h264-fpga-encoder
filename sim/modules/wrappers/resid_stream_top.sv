// Copyright 2026 Mark Gajevskis
// SPDX-License-Identifier: Apache-2.0

// Connect the unpacked feedback buses to the transform and quantiser on the same clock.
`default_nettype none
module resid_stream_top (
    input  wire clk, rst, mb_start,
    input  wire [1:0] mb_class,
    input  wire [5:0] qp_y, qp_c,
    input  wire [3:0] drop_luma,
    output wire i4_req, fwd_req,
    input  wire eval_regen_accepted, row_valid,
    output wire [4:0] fwd_blk,
    input  wire [31:0] src_row, pred_row,
    output wire lvl_valid,
    output wire [2:0] lvl_kind,
    output wire [4:0] lvl_blk,
    input  wire recon_ready,
    output wire recon_valid,
    output wire [4:0] recon_blk,
    output wire [1:0] recon_row,
    output wire [31:0] recon_pixels,
    output wire ql_we, ql_rd,
    output wire [3:0] ql_lane_we,
    output wire [6:0] ql_row [4],
    output wire signed [15:0] ql_wdata [4],
    input  wire signed [15:0] ql_rdata [4]
);
    wire u_in_valid, u_in_single, u_pre_valid, u_valid;
    wire [1:0] u_in_mode, u_in_post, u_pre_idx, u_idx;
    wire [7:0] u_in_tag, u_pre_tag, u_tag;
    wire signed [17:0] u_in_row [4], u_row [4];
    wire l_in_valid, l_in_iquant, l_in_dcmode, l_in_intra, l_valid;
    wire [5:0] l_in_qp;
    wire [1:0] l_in_dciq, l_in_cls [4];
    wire signed [17:0] l_in [4], l_dout [4];

    resid_stream stream (.handoff_fire(1'b0), .*);
    xform_rc transform (
        .clk, .rst, .in_valid(u_in_valid), .in_single(u_in_single),
        .in_mode(u_in_mode), .in_post(u_in_post), .in_tag(u_in_tag), .in_row(u_in_row),
        .pre_valid(u_pre_valid), .pre_idx(u_pre_idx), .pre_tag(u_pre_tag),
        .out_valid(u_valid), .out_idx(u_idx), .out_tag(u_tag), .out_row(u_row)
    );
    quant_lanes quantiser (
        .clk, .rst, .qp_set(1'b1), .qp(l_in_qp), .beat_valid(l_in_valid),
        .op_iquant(l_in_iquant), .dc_mode(l_in_dcmode), .intra_rounding(l_in_intra),
        .dc_iq(l_in_dciq), .cls(l_in_cls), .din(l_in), .out_valid(l_valid), .dout(l_dout)
    );
endmodule
`default_nettype wire
