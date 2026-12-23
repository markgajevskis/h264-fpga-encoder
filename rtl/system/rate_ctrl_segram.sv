// Copyright 2026 Mark Gajevskis
// SPDX-License-Identifier: Apache-2.0

// Store the rate controller's statistics segments in two identical arrays.
// Both start at zero and accept the same write on the rising edge. Reads are combinational,
// so the controller can update one word while looking up another.
`default_nettype none
module rate_ctrl_segram #(
    parameter int DW       = 31,
    parameter int AWD      = 1
) (
    input  wire           clk,
    // Write port with readback at the same address.
    input  wire           we,
    input  wire [AWD-1:0] waddr,
    input  wire [DW-1:0]  wdata,
    // Independent lookup and both read results.
    input  wire [AWD-1:0] raddr,
    output logic [DW-1:0] rdata_w,      // at waddr
    output logic [DW-1:0] rdata_r       // at raddr
);
    if (AWD > 5) begin : g_err
        $fatal(1, "rate_ctrl_segram: at most 32 words");
    end
    (* ram_style = "distributed" *) logic [DW-1:0] mem_w [2**AWD];
    (* ram_style = "distributed" *) logic [DW-1:0] mem_r [2**AWD];
    initial for (int i = 0; i < 2**AWD; i++) begin
        mem_w[i] = '0;
        mem_r[i] = '0;
    end
    always @(posedge clk)
        if (we) begin
            mem_w[waddr] <= wdata;
            mem_r[waddr] <= wdata;
        end
    assign rdata_w = mem_w[waddr];
    assign rdata_r = mem_r[raddr];
endmodule

`default_nettype wire
