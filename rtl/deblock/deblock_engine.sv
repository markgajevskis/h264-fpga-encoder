// Copyright 2026 Mark Gajevskis
// SPDX-License-Identifier: Apache-2.0

// Filter reconstructed intra, P16x16 and skip macroblocks for the reference picture.
// Set recon_unfiltered_top with recon_mb_done to bypass filtering of the upper boundary.
// Two slots let the tail fill one macroblock while the filter processes the other.
// Vertical edges precede horizontal edges. Right and bottom samples wait for neighbouring
// macroblocks, so final writes carry coordinates and can outlast the slot that held them.
//
// Hold chroma_qp_offset through frame_done. Map both sides before averaging at a boundary.
// Pulse frame_start before the first macroblock. Send 96 rows per macroblock in raster
// macroblock order, at most one row per clock. Pulse recon_mb_done with the filter parameters
// after the last row transfers. Output stalls can delay slot reuse. Wait for frame_done,
// one clock after the last accepted write, before starting another picture.

`default_nettype none

module deblock_engine #(
    parameter int W_MBS = 80,
    parameter int H_MBS = 45,
    localparam int MB_X_W = ($clog2(W_MBS) > 1) ? $clog2(W_MBS) : 1,
    localparam int MB_Y_W = ($clog2(H_MBS) > 1) ? $clog2(H_MBS) : 1,
    localparam int X_W = ($clog2(16 * W_MBS) > 1) ?
                         $clog2(16 * W_MBS) : 1,
    localparam int Y_W = ($clog2(16 * H_MBS) > 1) ?
                         $clog2(16 * H_MBS) : 1,
    localparam int Y_CTX_AW = ($clog2(16 * W_MBS) > 1) ?
                             $clog2(16 * W_MBS) : 1,
    localparam int C_CTX_AW = ($clog2(8 * W_MBS) > 1) ?
                             $clog2(8 * W_MBS) : 1,
    localparam int QP_CTX_AW = ($clog2(W_MBS) > 1) ? $clog2(W_MBS) : 1
) (
    input  wire                    clk,
    input  wire                    rst,
    input  wire                    frame_start,
    input  wire signed [4:0]       chroma_qp_offset,
    // Transfer rows 0..3 together for each of the 24 tags. The first sample is in bits 31..24.
    input  wire                    recon_valid,
    output wire                    recon_ready,
    input  wire [31:0]             recon_pixels,
    input  wire [4:0]              recon_tag,
    input  wire [1:0]              recon_row,
    // Capture position, QP, class (intra or inter), vector and non-zero flags on recon_mb_done.
    input  wire                    recon_mb_done,
    input  wire [MB_X_W-1:0]       recon_mb_x,
    input  wire [MB_Y_W-1:0]       recon_mb_y,
    input  wire [5:0]              recon_effective_qpy,
    input  wire                    recon_inter,
    input  wire                    recon_unfiltered_top,
    input  wire signed [15:0]      recon_mv_l0_x,
    input  wire signed [15:0]      recon_mv_l0_y,
    input  wire [15:0]             recon_luma_nz_4x4,

    // Each accepted write gives a plane (0 luma, 1 Cb, 2 Cr) and the first sample's coordinates.
    // final_keep selects the high two bytes or all four. Data stays stable until final_ready.
    output wire                    final_valid,
    input  wire                    final_ready,
    output wire [1:0]              final_plane,
    output wire [X_W-1:0]          final_x,
    output wire [Y_W-1:0]          final_y,
    output wire [31:0]             final_pixels,
    output wire [3:0]              final_keep,
    output wire                    final_frame_last,
    output wire                    frame_done,
    // mb_admit_ready allows early preparation. Only recon_ready permits a row transfer.
    output wire                    mb_admit_ready,
    // Capture and controller errors remain flagged until reset or frame_start.
    output wire                    fault
);

    // ---- Work slot ----
    // The filter reads and updates the oldest completed slot until it asserts work_release.
    wire work_valid, work_release;
    wire [MB_X_W-1:0] work_mb_x;
    wire [MB_Y_W-1:0] work_mb_y;
    wire [5:0] work_effective_qpy;
    wire work_inter, work_unfiltered_top;
    wire signed [15:0] work_mv_l0_x;
    wire signed [15:0] work_mv_l0_y;
    wire [15:0] work_luma_nz_4x4;
    wire work_rd_en;
    wire [1:0] work_rd_plane;
    wire [5:0] work_rd_addr;
    wire [31:0] work_rd_data;
    wire work_wr_en;
    wire [1:0] work_wr_plane;
    wire [5:0] work_wr_addr;
    wire [31:0] work_wr_data;

    // ---- Previous row ----
    // Store bottom samples by column and one QP per macroblock above the current row.
    wire ctx_y_re, ctx_y_we;
    wire [Y_CTX_AW-1:0] ctx_y_raddr, ctx_y_waddr;
    wire [31:0] ctx_y_rdata, ctx_y_wdata;
    wire ctx_cb_re, ctx_cb_we;
    wire [C_CTX_AW-1:0] ctx_cb_raddr, ctx_cb_waddr;
    wire [15:0] ctx_cb_rdata, ctx_cb_wdata;
    wire ctx_cr_re, ctx_cr_we;
    wire [C_CTX_AW-1:0] ctx_cr_raddr, ctx_cr_waddr;
    wire [15:0] ctx_cr_rdata, ctx_cr_wdata;
    wire ctx_qp_re, ctx_qp_we;
    wire [QP_CTX_AW-1:0] ctx_qp_raddr, ctx_qp_waddr;
    wire [5:0] ctx_qp_rdata, ctx_qp_wdata;
    wire capture_fault, controller_fault;
    wire controller_release_soon;

    // ---- Capture ----
    // Slot and context reads return one clock after the request.
    deblock_stream #(.W_MBS(W_MBS), .H_MBS(H_MBS)) u_capture (
        .clk(clk), .rst(rst), .frame_start(frame_start),
        .recon_valid(recon_valid), .recon_ready(recon_ready),
        .recon_pixels(recon_pixels), .recon_tag(recon_tag),
        .recon_row(recon_row), .recon_mb_done(recon_mb_done),
        .recon_mb_x(recon_mb_x), .recon_mb_y(recon_mb_y),
        .recon_effective_qpy(recon_effective_qpy),
        .recon_inter(recon_inter), .recon_unfiltered_top(recon_unfiltered_top),
        .recon_mv_l0_x(recon_mv_l0_x),
        .recon_mv_l0_y(recon_mv_l0_y),
        .recon_luma_nz_4x4(recon_luma_nz_4x4),
        .work_valid(work_valid), .work_release(work_release),
        .work_mb_x(work_mb_x), .work_mb_y(work_mb_y),
        .work_effective_qpy(work_effective_qpy),
        .work_inter(work_inter), .work_unfiltered_top(work_unfiltered_top),
        .work_mv_l0_x(work_mv_l0_x), .work_mv_l0_y(work_mv_l0_y),
        .work_luma_nz_4x4(work_luma_nz_4x4),
        .work_rd_en(work_rd_en), .work_rd_plane(work_rd_plane),
        .work_rd_addr(work_rd_addr), .work_rd_data(work_rd_data),
        .work_wr_en(work_wr_en), .work_wr_plane(work_wr_plane),
        .work_wr_addr(work_wr_addr), .work_wr_data(work_wr_data),
        .ctx_y_re(ctx_y_re), .ctx_y_raddr(ctx_y_raddr), .ctx_y_rdata(ctx_y_rdata),
        .ctx_y_we(ctx_y_we), .ctx_y_waddr(ctx_y_waddr), .ctx_y_wdata(ctx_y_wdata),
        .ctx_cb_re(ctx_cb_re), .ctx_cb_raddr(ctx_cb_raddr),
        .ctx_cb_rdata(ctx_cb_rdata), .ctx_cb_we(ctx_cb_we),
        .ctx_cb_waddr(ctx_cb_waddr), .ctx_cb_wdata(ctx_cb_wdata),
        .ctx_cr_re(ctx_cr_re), .ctx_cr_raddr(ctx_cr_raddr),
        .ctx_cr_rdata(ctx_cr_rdata), .ctx_cr_we(ctx_cr_we),
        .ctx_cr_waddr(ctx_cr_waddr), .ctx_cr_wdata(ctx_cr_wdata),
        .ctx_qp_re(ctx_qp_re), .ctx_qp_raddr(ctx_qp_raddr),
        .ctx_qp_rdata(ctx_qp_rdata), .ctx_qp_we(ctx_qp_we),
        .ctx_qp_waddr(ctx_qp_waddr), .ctx_qp_wdata(ctx_qp_wdata),
        .capture_fault(capture_fault)
    );

    // ---- Filtering ----
    // The controller reserves output space before issuing edges that produce final samples.
    deblock_filter_ctrl #(.W_MBS(W_MBS), .H_MBS(H_MBS)) u_ctrl (
        .chroma_qp_offset(chroma_qp_offset),
        .clk(clk), .rst(rst), .frame_start(frame_start),
        .work_valid(work_valid), .work_release(work_release),
        .work_mb_x(work_mb_x), .work_mb_y(work_mb_y),
        .work_effective_qpy(work_effective_qpy),
        .work_inter(work_inter), .work_unfiltered_top(work_unfiltered_top),
        .work_mv_l0_x(work_mv_l0_x), .work_mv_l0_y(work_mv_l0_y),
        .work_luma_nz_4x4(work_luma_nz_4x4),
        .work_rd_en(work_rd_en), .work_rd_plane(work_rd_plane),
        .work_rd_addr(work_rd_addr), .work_rd_data(work_rd_data),
        .work_wr_en(work_wr_en), .work_wr_plane(work_wr_plane),
        .work_wr_addr(work_wr_addr), .work_wr_data(work_wr_data),
        .ctx_y_re(ctx_y_re), .ctx_y_raddr(ctx_y_raddr), .ctx_y_rdata(ctx_y_rdata),
        .ctx_y_we(ctx_y_we), .ctx_y_waddr(ctx_y_waddr), .ctx_y_wdata(ctx_y_wdata),
        .ctx_cb_re(ctx_cb_re), .ctx_cb_raddr(ctx_cb_raddr),
        .ctx_cb_rdata(ctx_cb_rdata), .ctx_cb_we(ctx_cb_we),
        .ctx_cb_waddr(ctx_cb_waddr), .ctx_cb_wdata(ctx_cb_wdata),
        .ctx_cr_re(ctx_cr_re), .ctx_cr_raddr(ctx_cr_raddr),
        .ctx_cr_rdata(ctx_cr_rdata), .ctx_cr_we(ctx_cr_we),
        .ctx_cr_waddr(ctx_cr_waddr), .ctx_cr_wdata(ctx_cr_wdata),
        .ctx_qp_re(ctx_qp_re), .ctx_qp_raddr(ctx_qp_raddr),
        .ctx_qp_rdata(ctx_qp_rdata), .ctx_qp_we(ctx_qp_we),
        .ctx_qp_waddr(ctx_qp_waddr), .ctx_qp_wdata(ctx_qp_wdata),
        .final_valid(final_valid), .final_ready(final_ready),
        .final_plane(final_plane), .final_x(final_x), .final_y(final_y),
        .final_pixels(final_pixels), .final_keep(final_keep),
        .final_frame_last(final_frame_last), .frame_done(frame_done),
        .work_release_soon(controller_release_soon),
        .controller_fault(controller_fault)
    );

    assign mb_admit_ready = recon_ready || controller_release_soon;
    assign fault = capture_fault | controller_fault;
endmodule

`default_nettype wire
