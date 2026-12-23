// Copyright 2026 Mark Gajevskis
// SPDX-License-Identifier: Apache-2.0

// Store a circular buffer at its exact depth with independent read and write ports.
// Two power-of-two banks and an optional remainder avoid rounding the entire memory up.
// Use addresses below DEPTH. Reads return one clock later and hold between requests.
// A simultaneous write to the same address leaves the old word on the read port.
`default_nettype none
module ring_ram #(
    parameter int DEPTH = 23040,                         // a multiple of 4
    parameter int WIDTH = 16,
    localparam int AW = $clog2(DEPTH)
) (
    input  wire              clk,
    // Write one word when we is high.
    input  wire              we,
    input  wire  [AW-1:0]    waddr,
    input  wire  [WIDTH-1:0] wdata,
    // Read one word when re is high.
    input  wire              re,
    input  wire  [AW-1:0]    raddr,
    output wire  [WIDTH-1:0] rdata
);
    localparam int N0 = 1 << (AW - 1);                   // bank 0: words 0 to N0-1
    localparam int A1 = $clog2(DEPTH - N0 + 1) - 1;
    localparam int N1 = 1 << A1;                         // bank 1: from N0 on
    localparam int N2 = DEPTH - N0 - N1;                 // bank 2: from N0+N1 on, 0 <= N2 < N1
    localparam int A2 = (N2 > 1) ? $clog2(N2) : 1;

    if (DEPTH < 4 || DEPTH % 4 != 0) begin : g_depth
        $fatal(1, "ring_ram: DEPTH=%0d must be a positive multiple of 4", DEPTH);
    end

    // Each bank starts on a multiple of its address span, so low address bits give the word index.
    wire w0 = !waddr[AW-1], r0 = !raddr[AW-1];
    wire w1 = waddr[AW-1:A1] == (AW-A1)'(N0 >> A1);
    wire r1 = raddr[AW-1:A1] == (AW-A1)'(N0 >> A1);

    logic [WIDTH-1:0] bank0 [0:N0-1];
    logic [WIDTH-1:0] bank1 [0:N1-1];
    logic [WIDTH-1:0] q0, q1;
    logic             sel0, sel1;                        // the bank of the last read

    always_ff @(posedge clk) begin
        if (we && w0) bank0[waddr[AW-2:0]] <= wdata;
        if (re)       q0 <= bank0[raddr[AW-2:0]];
    end
    always_ff @(posedge clk) begin
        if (we && w1) bank1[waddr[A1-1:0]] <= wdata;
        if (re)       q1 <= bank1[raddr[A1-1:0]];
    end
    always_ff @(posedge clk) if (re) begin
        sel0 <= r0;
        sel1 <= r1;
    end

    if (N2 > 0) begin : g_rest
        logic [WIDTH-1:0] bank2 [0:N2-1];
        logic [WIDTH-1:0] q2;
        always_ff @(posedge clk) begin
            if (we && !w0 && !w1) bank2[waddr[A2-1:0]] <= wdata;
            if (re)               q2 <= bank2[raddr[A2-1:0]];
        end
        assign rdata = sel0 ? q0 : sel1 ? q1 : q2;
    end else begin : g_two
        assign rdata = sel0 ? q0 : q1;
    end
endmodule
`default_nettype wire
