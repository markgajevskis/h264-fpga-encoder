// Copyright 2026 Mark Gajevskis
// SPDX-License-Identifier: Apache-2.0

// nal_packetizer inserts emulation prevention bytes into the payload of one H.264 NAL unit.
// After two output zeros, send 03 before a payload byte in 00..03 so the payload cannot
// imitate a start code. Each insertion takes one extra output clock.
//
// Present each byte for one clock only. The queue takes every valid byte while it has space,
// even with in_ready low. Use in_ready to stop upstream production. It falls at two queued
// bytes, leaving space for two more in flight. An input presented at full occupancy is lost.
//
// The first edge of a fresh unit stores a valid byte and the next drives it on the output.
// Take every out_valid byte. Pulse flush only after draining the unit and before the next
// payload. It discards queued bytes and clears the output and zero count.

`default_nettype none

module nal_packetizer (
    // Rising-edge clock and synchronous reset.
    input  wire        clk,
    input  wire        rst,

    // Unescaped payload from the bit writer and early warning to the entropy coder.
    input  wire        in_valid,
    input  wire  [7:0] in_data,
    output logic       in_ready,

    // Clear the queue and zero count between units.
    input  wire        flush,

    // Escaped payload, at most one byte per clock.
    output logic       out_valid,
    output logic [7:0] out_data
);

    // Consecutive output zeros, at most two. The next zero byte would first get an insertion.
    logic [1:0] zero_run;

    logic [7:0] fifo [0:3];
    logic [1:0] rd_ptr, wr_ptr;
    logic [2:0] count;

    // The bit writer cannot stall bytes already on their way. Test actual space here.
    wire push = in_valid && (count < 3'd4);
    wire head_is_epb_target = (count != 3'd0) && (zero_run == 2'd2)
                            && (fifo[rd_ptr] <= 8'h03);
    wire pop  = (count != 3'd0) && !head_is_epb_target;

    always_comb in_ready = (count <= 3'd1);

    always_ff @(posedge clk) begin
        if (rst || flush) begin
            zero_run  <= 2'd0;
            rd_ptr    <= 2'd0;
            wr_ptr    <= 2'd0;
            count     <= 3'd0;
            out_valid <= 1'b0;
            out_data  <= 8'h00;
        end else begin
            if (push) begin
                fifo[wr_ptr] <= in_data;
                wr_ptr       <= wr_ptr + 2'd1;
            end

            if (head_is_epb_target) begin
                // Leave the payload byte at the head for the next clock.
                out_valid <= 1'b1;
                out_data  <= 8'h03;
                zero_run  <= 2'd0;
            end else if (count != 3'd0) begin
                out_valid <= 1'b1;
                out_data  <= fifo[rd_ptr];
                rd_ptr    <= rd_ptr + 2'd1;
                if (fifo[rd_ptr] == 8'h00)
                    zero_run <= zero_run + 2'd1;
                else
                    zero_run <= 2'd0;
            end else begin
                out_valid <= 1'b0;
                out_data  <= 8'h00;
            end

            count <= count + 3'(push) - 3'(pop);
        end
    end
endmodule

`default_nettype wire
