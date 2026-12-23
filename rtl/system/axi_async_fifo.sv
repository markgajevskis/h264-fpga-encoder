// Copyright 2026 Mark Gajevskis
// SPDX-License-Identifier: Apache-2.0

// This FIFO passes words between independent clocks through a shared memory.
// Each side sees the other Gray pointer through two registers, so space and data can take
// two receiving edges to become visible. Bound pointer delay and skew to the faster period.
// DEPTH must be a power of two and at least four. Assert both resets together
// asynchronously and release each on its own clock.
`default_nettype none
module axi_async_fifo #(parameter int WIDTH=8, DEPTH=32) (
    // Hold each valid word until accepted on wclk.
    input wire wclk, wrst, wvalid, output wire wready,
    input wire [WIDTH-1:0] wdata,
    // The asynchronous read holds the head word until accepted on rclk.
    input wire rclk, rrst, output wire rvalid, input wire rready,
    output wire [WIDTH-1:0] rdata
);
    localparam int A = $clog2(DEPTH);
    logic [WIDTH-1:0] mem [DEPTH];
    logic [A:0] wp, rp, wg, rg;
    (* ASYNC_REG = "TRUE" *) logic [A:0] rg1, rg2, wg1, wg2;
    wire [A:0] wn = wp + {{A{1'b0}}, (wvalid && wready)};
    wire [A:0] rn = rp + {{A{1'b0}}, (rvalid && rready)};
    // One lap separates full from empty. In Gray code that lap inverts the two high bits.
    assign wready = !wrst && (wg != {~rg2[A:A-1], rg2[A-2:0]});
    assign rvalid = !rrst && (rg != wg2);
    assign rdata = mem[rp[A-1:0]];
    initial assert (DEPTH >= 4 && (DEPTH & (DEPTH-1)) == 0);
    always_ff @(posedge wclk) if (wvalid && wready) mem[wp[A-1:0]] <= wdata;
    always_ff @(posedge wclk or posedge wrst) begin
        if (wrst) begin wp <= '0; wg <= '0; rg1 <= '0; rg2 <= '0; end
        else begin
            rg1 <= rg; rg2 <= rg1;
            wp <= wn; wg <= (wn >> 1) ^ wn;
        end
    end
    always_ff @(posedge rclk or posedge rrst) begin
        if (rrst) begin rp <= '0; rg <= '0; wg1 <= '0; wg2 <= '0; end
        else begin
            wg1 <= wg; wg2 <= wg1;
            rp <= rn; rg <= (rn >> 1) ^ rn;
        end
    end
endmodule
`default_nettype wire
