// Copyright 2026 Mark Gajevskis
// SPDX-License-Identifier: Apache-2.0

// Buffer the Annex B byte stream and mark the last byte of each access unit for AXI4-Stream.
// Every valid byte enters without a handshake. Pulse done with the last byte or later,
// before the next unit. Each byte waits for another byte or done to determine its last flag.
// With consecutive bytes and an empty FIFO, the first reaches the output after three clocks.
//
// The registered hold requests a pause between macroblocks when fewer than HOLD_FREE
// memory entries remain. Allow room for the delay and all bytes already in flight,
// including headers, emulation prevention and the end of the slice.
`default_nettype none
module bs_out_axis #(
    parameter int DEPTH = 4096,
    parameter int HOLD_FREE = 2048
) (
    input  wire       clk,
    input  wire       rst,
    // Bytes and end of access unit from the core.
    input  wire       out_valid,
    input  wire [7:0] out_data,
    input  wire       done,
    // AXI4-Stream output with one access unit per packet.
    input  wire       m_tready,
    output wire       m_tvalid,
    output wire [7:0] m_tdata,
    output wire       m_tlast,
    // Slow the entropy coder. Overflow or an empty access unit sets fault until reset.
    output logic      entropy_release_hold,
    output logic      fault
);
    localparam int AW = $clog2(DEPTH);

    initial begin
        assert (DEPTH >= 16 && (DEPTH & (DEPTH-1)) == 0 && HOLD_FREE < DEPTH)
            else $fatal(1, "bs_out_axis: DEPTH must be a power of two, at least 16 and greater than HOLD_FREE");
    end

    // ---- Last byte detection ----
    // A following byte releases its predecessor. A marked byte needs no successor.
    logic       pend_v, pend_last;
    logic [7:0] pend_d;
    wire        push   = pend_v && (out_valid || pend_last);
    wire [8:0]  push_w = {pend_last, pend_d};

    // ---- Output FIFO ----
    // The memory read register holds both data and last across an output stall.
    logic [8:0]  mem [DEPTH];
    logic [AW-1:0] wp, rp;
    logic [AW:0]   used;            // entries in mem, excluding the output reg
    logic          out_v;
    logic [8:0]    out_d;
    wire           re = (used != '0) && (!out_v || m_tready);

    assign m_tvalid = out_v;
    assign m_tdata  = out_d[7:0];
    assign m_tlast  = out_d[8];

    always_ff @(posedge clk) begin : ram
        if (push && !rst) mem[wp] <= push_w;
        if (re) out_d <= mem[rp];
    end

    always_ff @(posedge clk) begin
        if (rst) begin
            pend_v <= 1'b0; pend_last <= 1'b0; pend_d <= '0;
            wp <= '0; rp <= '0; used <= '0; out_v <= 1'b0;
            entropy_release_hold <= 1'b0; fault <= 1'b0;
        end else begin
            // A separate done pulse marks the waiting byte for a push on the next clock.
            if (out_valid) begin
                pend_v <= 1'b1; pend_d <= out_data; pend_last <= done;
            end else begin
                if (push) pend_v <= 1'b0;
                if (done) begin
                    if (pend_v && !pend_last) pend_last <= 1'b1;
                    else fault <= 1'b1;          // empty access unit
                end
            end
            if (push) begin
                if (int'(used) == DEPTH) fault <= 1'b1;   // overflow
                wp <= wp + 1'b1;
            end
            if (re) rp <= rp + 1'b1;
            used <= used + (AW+1)'(push) - (AW+1)'(re);
            if (re) out_v <= 1'b1;
            else if (m_tready) out_v <= 1'b0;
            entropy_release_hold <= (DEPTH - int'(used)) < HOLD_FREE;
        end
    end
endmodule
`default_nettype wire
