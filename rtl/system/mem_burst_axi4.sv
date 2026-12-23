// Copyright 2026 Mark Gajevskis
// SPDX-License-Identifier: Apache-2.0

// Bridge the core's 128-bit memory burst port to AXI4 on ui_clk.
// A dual-clock FIFO per channel transfers up to one beat per local clock. Each pointer
// crosses two synchronizer registers, so latency depends on both clocks and FIFO occupancy.
// Hold valid and payload until ready. The core must accept each write response on arrival.
// Either reset discards all outstanding transfers. Reset clients and memory controller
// together. Each domain releases its FIFOs after two local clock edges.
`default_nettype none
module mem_burst_axi4 #(parameter int FIFO_DEPTH = 32) (
    input wire clk,
    input wire rst,
    input wire ui_clk,
    input wire ui_rst,
    // Core command, write data and returns. Length is beats minus one.
    input wire s_cmd_valid,
    input wire s_cmd_we,
    input wire [27:0] s_cmd_addr,
    input wire [7:0] s_cmd_len,
    input wire s_wdata_valid,
    input wire [127:0] s_wdata,
    input wire [15:0] s_wstrb,
    input wire s_wlast,
    input wire s_rdata_ready,
    output wire s_cmd_ready,
    output wire s_wdata_ready,
    output wire s_wresp_valid,
    output wire s_rdata_valid,
    output wire [127:0] s_rdata,
    output wire s_rlast,
    output wire fault,
    // AXI4 write address.
    output wire [3:0] m_axi_awid,
    output wire [27:0] m_axi_awaddr,
    output wire [7:0] m_axi_awlen,
    output wire [2:0] m_axi_awsize,
    output wire [1:0] m_axi_awburst,
    output wire m_axi_awlock,
    output wire [3:0] m_axi_awcache,
    output wire [2:0] m_axi_awprot,
    output wire [3:0] m_axi_awqos,
    output wire m_axi_awvalid,
    input wire m_axi_awready,
    // AXI4 read address.
    output wire [3:0] m_axi_arid,
    output wire [27:0] m_axi_araddr,
    output wire [7:0] m_axi_arlen,
    output wire [2:0] m_axi_arsize,
    output wire [1:0] m_axi_arburst,
    output wire m_axi_arlock,
    output wire [3:0] m_axi_arcache,
    output wire [2:0] m_axi_arprot,
    output wire [3:0] m_axi_arqos,
    output wire m_axi_arvalid,
    input wire m_axi_arready,
    // AXI4 write data and channel handshakes.
    output wire [127:0] m_axi_wdata,
    output wire [15:0] m_axi_wstrb,
    output wire m_axi_wlast,
    output wire m_axi_wvalid,
    output wire m_axi_bready,
    output wire m_axi_rready,
    input wire m_axi_wready,
    // AXI4 write responses and read data.
    input wire [3:0] m_axi_bid,
    input wire [1:0] m_axi_bresp,
    input wire m_axi_bvalid,
    input wire [3:0] m_axi_rid,
    input wire [127:0] m_axi_rdata,
    input wire [1:0] m_axi_rresp,
    input wire m_axi_rlast,
    input wire m_axi_rvalid
);
    wire reset_any = rst | ui_rst;
    (* ASYNC_REG = "TRUE" *) logic [1:0] core_reset, mem_reset;
    always_ff @(posedge clk or posedge reset_any)
        if (reset_any) core_reset <= 2'b11;
        else core_reset <= {core_reset[0], 1'b0};
    always_ff @(posedge ui_clk or posedge reset_any)
        if (reset_any) mem_reset <= 2'b11;
        else mem_reset <= {mem_reset[0], 1'b0};
    wire crst = core_reset[1], urst = mem_reset[1];
    wire awready_core, arready_core, bvalid_core;
    wire [5:0] bcore;
    wire [134:0] rcore;
    // ---- Burst attributes ----
    // Use full-width incrementing bursts. A single ID preserves response order in each direction.
    assign s_cmd_ready = !crst && (s_cmd_we ? awready_core : arready_core);
    assign m_axi_awid = 4'b0;
    assign m_axi_awsize = 3'd4;
    assign m_axi_awburst = 2'b01;
    assign m_axi_awlock = 1'b0;
    assign m_axi_awcache = 4'b0011;
    assign m_axi_awprot = 3'b0;
    assign m_axi_awqos = 4'b0;
    assign m_axi_arid = 4'b0;
    assign m_axi_arsize = 3'd4;
    assign m_axi_arburst = 2'b01;
    assign m_axi_arlock = 1'b0;
    assign m_axi_arcache = 4'b0011;
    assign m_axi_arprot = 3'b0;
    assign m_axi_arqos = 4'b0;
    // ---- Clock crossing ----
    // Write addresses and data can advance independently. Preserve order within each channel.
    axi_async_fifo #(.WIDTH(36), .DEPTH(FIFO_DEPTH)) aw_fifo (
        .wclk(clk), .wrst(crst), .wvalid(s_cmd_valid && s_cmd_we), .wready(awready_core), .wdata({s_cmd_addr, s_cmd_len}),
        .rclk(ui_clk), .rrst(urst), .rvalid(m_axi_awvalid), .rready(m_axi_awready), .rdata({m_axi_awaddr, m_axi_awlen}));
    axi_async_fifo #(.WIDTH(36), .DEPTH(FIFO_DEPTH)) ar_fifo (
        .wclk(clk), .wrst(crst), .wvalid(s_cmd_valid && !s_cmd_we), .wready(arready_core), .wdata({s_cmd_addr, s_cmd_len}),
        .rclk(ui_clk), .rrst(urst), .rvalid(m_axi_arvalid), .rready(m_axi_arready), .rdata({m_axi_araddr, m_axi_arlen}));
    axi_async_fifo #(.WIDTH(145), .DEPTH(FIFO_DEPTH)) w_fifo (
        .wclk(clk), .wrst(crst), .wvalid(s_wdata_valid), .wready(s_wdata_ready), .wdata({s_wlast, s_wstrb, s_wdata}),
        .rclk(ui_clk), .rrst(urst), .rvalid(m_axi_wvalid), .rready(m_axi_wready), .rdata({m_axi_wlast, m_axi_wstrb, m_axi_wdata}));
    axi_async_fifo #(.WIDTH(6), .DEPTH(FIFO_DEPTH)) b_fifo (
        .wclk(ui_clk), .wrst(urst), .wvalid(m_axi_bvalid), .wready(m_axi_bready), .wdata({m_axi_bid, m_axi_bresp}),
        .rclk(clk), .rrst(crst), .rvalid(bvalid_core), .rready(1'b1), .rdata(bcore));
    axi_async_fifo #(.WIDTH(135), .DEPTH(FIFO_DEPTH)) r_fifo (
        .wclk(ui_clk), .wrst(urst), .wvalid(m_axi_rvalid), .wready(m_axi_rready), .wdata({m_axi_rid, m_axi_rresp, m_axi_rlast, m_axi_rdata}),
        .rclk(clk), .rrst(crst), .rvalid(s_rdata_valid), .rready(s_rdata_ready), .rdata(rcore));
    assign s_wresp_valid = bvalid_core;
    assign {s_rlast, s_rdata} = rcore[128:0];
    // ---- Response checks ----
    // Latch a nonzero ID or response code when the core consumes the response.
    logic fault_q;
    assign fault = fault_q;
    always_ff @(posedge clk) begin
        if (crst) fault_q <= 1'b0;
        else if ((bvalid_core && bcore != 0) ||
                 (s_rdata_valid && s_rdata_ready && rcore[134:129] != 0))
            fault_q <= 1'b1;
    end
    always_ff @(posedge clk) if (!crst && s_cmd_valid && s_cmd_ready) begin
        assert (s_cmd_addr[3:0] == 0);
        assert (s_cmd_len < 16);
        assert ({1'b0,s_cmd_addr[11:0]} + ((13'(s_cmd_len)+1) << 4) <= 4096);
    end
endmodule

`default_nettype wire
