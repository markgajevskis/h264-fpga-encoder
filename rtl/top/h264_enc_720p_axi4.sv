// Copyright 2026 Mark Gajevskis
// SPDX-License-Identifier: Apache-2.0

// h264_enc_720p_axi4 encodes 8-bit 4:2:0 video using an AXI4 master for reference pictures.
// Version 1.4.0
//
// Each request sets slice spacing, refresh rows and whether to drop sparse inter luma levels.
// An IDR or refresh cycle start also sets the chroma QP offset until the next PPS.
//
// h264_enc_720p runs on clk. Each of the five AXI channels crosses to or from axi_clk through
// its own 32-entry asynchronous FIFO in mem_burst_axi4. The clocks can be unrelated.
// Hold valid and payload until ready on the rising edge of the relevant clock. Memory and
// stream stalls can delay picture completion. Write data can arrive before address acceptance.
//
// Either active-high reset asserts both domains' reset signals asynchronously. Each domain
// releases reset on its second rising edge after both inputs go low. Reset the interconnect
// and memory interface too. Pending transactions are abandoned and late responses would
// belong to the wrong picture. Restart with an IDR. A short axi_rst can fall between clk edges.
//
// Hold frame_start and its settings until frame_ready. Keep qp stable until every requested
// picture has both a picture_done pulse and a transfer with m_tlast, in either order. The
// encoder limits qp to 10..51. After setting a different qp, request an IDR.
//
// Bursts increment in 16-byte beats, start on a beat boundary and stay within one 4 KiB page.
// Up to 16 writes and eight reads can be outstanding. Honour the write strobes and make
// written bytes visible to subsequent reads before returning the write response.
//
// A nonzero response ID or a response other than OKAY sets axi_fault when consumed on clk.
// Coding continues with the returned data. Discard affected pictures and reset both sides.
// A missing response can stall the encoder indefinitely without setting axi_fault.
`default_nettype none
module h264_enc_720p_axi4 #(
    // Dimensions in macroblocks and byte addresses of two non-overlapping, 16-byte aligned banks.
    parameter int W_MBS = 80,
    parameter int H_MBS = 45,
    parameter logic [27:0] PIC0_BASE = 28'h000_0000,
    parameter logic [27:0] PIC1_BASE = 28'h020_0000,
    parameter int CROP_BOTTOM = 0                   // Coded luma lines below the picture, even, 0 to 14.
) (
    // Only the m_axi_* channels use axi_clk. Status and both streams use clk.
    input  wire               clk,
    input  wire               rst,
    input  wire               axi_clk,
    input  wire               axi_rst,
    // Select IDR (0) or P (1). Count frame_num from zero modulo 16.
    input  wire               frame_start,
    output wire               frame_ready,
    input  wire               frame_is_p,
    input  wire [9:0]         frame_slice_rows,     // Macroblock rows per slice, zero for no regular cuts.
    input  wire [9:0]         frame_refresh_rows,   // Intra rows per P picture, zero to stop the cycle.
    input  wire signed [4:0]  frame_chroma_qp_offset, // Sampled with the request, applied with a PPS.
    input  wire               frame_drop,           // Drop sparse unit levels in inter luma.
    input  wire [3:0]         frame_num,
    input  wire [3:0]         idr_pic_id,
    input  wire [5:0]         qp,
    // Sample omitted picture count and set_* with the request. Zero set_cbr selects constant QP.
    input  wire [7:0]         frame_gap,
    input  wire               set_cbr,
    input  wire [23:0]        set_mean,
    input  wire [23:0]        set_p_target,
    input  wire [23:0]        set_idr_target,
    input  wire [23:0]        set_buf,
    input  wire [5:0]         set_qp_min,
    input  wire [5:0]         set_qp_max,
    // Pulse to restart rate control on the next request or clear the status counters and peak.
    input  wire               rc_reset,
    input  wire               st_clear,
    // Send lines in groups of Y, CbCr, Y, first sample low. Mark picture start with s_tuser
    // and each line end with s_tlast.
    input  wire               s_tvalid,
    output wire               s_tready,
    input  wire [15:0]        s_tdata,
    input  wire               s_tuser,
    input  wire               s_tlast,
    // Annex B output, one byte per transfer. m_tlast marks the last byte of a picture.
    output wire               m_tvalid,
    input  wire               m_tready,
    output wire [7:0]         m_tdata,
    output wire               m_tlast,
    // picture_done marks memory completion. Timing counters and encoder faults follow.
    // The bridge holds axi_fault high until reset.
    output wire               picture_done,
    output wire [15:0]        commit_count,
    output wire [23:0]        picture_cycles,
    output wire               picture_cycles_valid,
    output wire [23:0]        boundary_cycles,
    output wire               boundary_cycles_valid,
    output wire [15:0]        max_mb_cycles,
    output wire [7:0]         fault_vec,
    output wire               axi_fault,
    // Buffer fullness and peak, picture bytes and target, row QPs and rate control counters.
    output wire [23:0]        st_f,
    output wire [23:0]        st_f_hwm,
    output wire [23:0]        st_pic_bytes,
    output wire [23:0]        st_target,
    output wire [5:0]         st_start_qp,
    output wire [5:0]         st_qp_lo,
    output wire [5:0]         st_qp_hi,
    output wire [15:0]        st_rows_at_max,
    output wire [15:0]        st_guard,
    output wire [15:0]        st_overflow,

    // AXI4 write address. Each write is a single beat with ID zero.
    output wire [3:0]         m_axi_awid,
    output wire [27:0]        m_axi_awaddr,
    output wire [7:0]         m_axi_awlen,
    output wire [2:0]         m_axi_awsize,
    output wire [1:0]         m_axi_awburst,
    output wire               m_axi_awlock,
    output wire [3:0]         m_axi_awcache,
    output wire [2:0]         m_axi_awprot,
    output wire [3:0]         m_axi_awqos,
    output wire               m_axi_awvalid,
    input  wire               m_axi_awready,
    // Write data and byte enables. Strobe bit zero selects the lowest address.
    output wire [127:0]       m_axi_wdata,
    output wire [15:0]        m_axi_wstrb,
    output wire               m_axi_wlast,
    output wire               m_axi_wvalid,
    input  wire               m_axi_wready,
    // One response per write in command order.
    input  wire [3:0]         m_axi_bid,
    input  wire [1:0]         m_axi_bresp,
    input  wire               m_axi_bvalid,
    output wire               m_axi_bready,
    // AXI4 read address. Fetch one or two beats with ID zero.
    output wire [3:0]         m_axi_arid,
    output wire [27:0]        m_axi_araddr,
    output wire [7:0]         m_axi_arlen,
    output wire [2:0]         m_axi_arsize,
    output wire [1:0]         m_axi_arburst,
    output wire               m_axi_arlock,
    output wire [3:0]         m_axi_arcache,
    output wire [2:0]         m_axi_arprot,
    output wire [3:0]         m_axi_arqos,
    output wire               m_axi_arvalid,
    input  wire               m_axi_arready,
    // Return read data in order with rlast on the final beat.
    input  wire [3:0]         m_axi_rid,
    input  wire [127:0]       m_axi_rdata,
    input  wire [1:0]         m_axi_rresp,
    input  wire               m_axi_rlast,
    input  wire               m_axi_rvalid,
    output wire               m_axi_rready
);
    // ---- Reset and picture admission ----
    // Match the bridge's release delay on clk. Suppress request acceptance throughout reset.
    wire reset_any = rst | axi_rst;
    (* ASYNC_REG = "TRUE" *) logic [1:0] enc_reset;
    always_ff @(posedge clk or posedge reset_any)
        if (reset_any) enc_reset <= 2'b11;
        else enc_reset <= {enc_reset[0], 1'b0};
    wire enc_rst = enc_reset[1];

    wire core_frame_ready;
    assign frame_ready = core_frame_ready && !enc_rst;

    // ---- Encoder burst port ----
    // These signals stay in the encoder clock domain. The bridge separates read and write commands.
    wire         mem_cmd_valid, mem_cmd_ready, mem_cmd_we;
    wire [27:0]  mem_cmd_addr;
    wire [7:0]   mem_cmd_len;
    wire         mem_wdata_valid, mem_wdata_ready, mem_wlast, mem_wresp_valid;
    wire [127:0] mem_wdata, mem_rdata;
    wire [15:0]  mem_wstrb;
    wire         mem_rdata_valid, mem_rdata_ready, mem_rlast;

    h264_enc_720p #(
        .W_MBS(W_MBS), .H_MBS(H_MBS), .PIC0_BASE(PIC0_BASE), .PIC1_BASE(PIC1_BASE), .CROP_BOTTOM(CROP_BOTTOM)
    ) u_enc (
        .clk(clk), .rst(enc_rst),
        .frame_start(frame_start), .frame_ready(core_frame_ready),
        .frame_is_p(frame_is_p), .frame_num(frame_num), .idr_pic_id(idr_pic_id), .qp(qp),
        .frame_slice_rows(frame_slice_rows), .frame_refresh_rows(frame_refresh_rows), .frame_drop(frame_drop),
        .frame_chroma_qp_offset(frame_chroma_qp_offset),
        .frame_gap(frame_gap), .set_cbr(set_cbr), .set_mean(set_mean),
        .set_p_target(set_p_target), .set_idr_target(set_idr_target), .set_buf(set_buf),
        .set_qp_min(set_qp_min), .set_qp_max(set_qp_max),
        .rc_reset(rc_reset), .st_clear(st_clear),
        .s_tvalid(s_tvalid), .s_tready(s_tready), .s_tdata(s_tdata),
        .s_tuser(s_tuser), .s_tlast(s_tlast),
        .m_tvalid(m_tvalid), .m_tready(m_tready), .m_tdata(m_tdata), .m_tlast(m_tlast),
        .mem_cmd_valid(mem_cmd_valid), .mem_cmd_ready(mem_cmd_ready), .mem_cmd_we(mem_cmd_we),
        .mem_cmd_addr(mem_cmd_addr), .mem_cmd_len(mem_cmd_len),
        .mem_wdata_valid(mem_wdata_valid), .mem_wdata_ready(mem_wdata_ready),
        .mem_wdata(mem_wdata), .mem_wstrb(mem_wstrb), .mem_wlast(mem_wlast),
        .mem_wresp_valid(mem_wresp_valid),
        .mem_rdata_valid(mem_rdata_valid), .mem_rdata_ready(mem_rdata_ready),
        .mem_rdata(mem_rdata), .mem_rlast(mem_rlast),
        .picture_done(picture_done), .commit_count(commit_count),
        .picture_cycles(picture_cycles), .picture_cycles_valid(picture_cycles_valid),
        .boundary_cycles(boundary_cycles), .boundary_cycles_valid(boundary_cycles_valid),
        .max_mb_cycles(max_mb_cycles), .fault_vec(fault_vec),
        .st_f(st_f), .st_f_hwm(st_f_hwm), .st_pic_bytes(st_pic_bytes), .st_target(st_target),
        .st_start_qp(st_start_qp), .st_qp_lo(st_qp_lo), .st_qp_hi(st_qp_hi),
        .st_rows_at_max(st_rows_at_max), .st_guard(st_guard), .st_overflow(st_overflow)
    );

    // ---- AXI4 clock crossing ----
    // Pass both resets to the bridge so either one clears both ends of every queue.
    mem_burst_axi4 u_bridge (
        .clk(clk), .rst(rst), .ui_clk(axi_clk), .ui_rst(axi_rst),
        .s_cmd_valid(mem_cmd_valid), .s_cmd_ready(mem_cmd_ready), .s_cmd_we(mem_cmd_we),
        .s_cmd_addr(mem_cmd_addr), .s_cmd_len(mem_cmd_len),
        .s_wdata_valid(mem_wdata_valid), .s_wdata_ready(mem_wdata_ready),
        .s_wdata(mem_wdata), .s_wstrb(mem_wstrb), .s_wlast(mem_wlast),
        .s_wresp_valid(mem_wresp_valid),
        .s_rdata_valid(mem_rdata_valid), .s_rdata_ready(mem_rdata_ready),
        .s_rdata(mem_rdata), .s_rlast(mem_rlast),
        .fault(axi_fault),
        .m_axi_awid(m_axi_awid), .m_axi_awaddr(m_axi_awaddr), .m_axi_awlen(m_axi_awlen),
        .m_axi_awsize(m_axi_awsize), .m_axi_awburst(m_axi_awburst),
        .m_axi_awlock(m_axi_awlock), .m_axi_awcache(m_axi_awcache),
        .m_axi_awprot(m_axi_awprot), .m_axi_awqos(m_axi_awqos),
        .m_axi_awvalid(m_axi_awvalid), .m_axi_awready(m_axi_awready),
        .m_axi_wdata(m_axi_wdata), .m_axi_wstrb(m_axi_wstrb), .m_axi_wlast(m_axi_wlast),
        .m_axi_wvalid(m_axi_wvalid), .m_axi_wready(m_axi_wready),
        .m_axi_bid(m_axi_bid), .m_axi_bresp(m_axi_bresp), .m_axi_bvalid(m_axi_bvalid),
        .m_axi_bready(m_axi_bready),
        .m_axi_arid(m_axi_arid), .m_axi_araddr(m_axi_araddr), .m_axi_arlen(m_axi_arlen),
        .m_axi_arsize(m_axi_arsize), .m_axi_arburst(m_axi_arburst),
        .m_axi_arlock(m_axi_arlock), .m_axi_arcache(m_axi_arcache),
        .m_axi_arprot(m_axi_arprot), .m_axi_arqos(m_axi_arqos),
        .m_axi_arvalid(m_axi_arvalid), .m_axi_arready(m_axi_arready),
        .m_axi_rid(m_axi_rid), .m_axi_rdata(m_axi_rdata), .m_axi_rresp(m_axi_rresp),
        .m_axi_rlast(m_axi_rlast), .m_axi_rvalid(m_axi_rvalid), .m_axi_rready(m_axi_rready)
    );
endmodule
`default_nettype wire
