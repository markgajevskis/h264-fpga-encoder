// Copyright 2026 Mark Gajevskis
// SPDX-License-Identifier: Apache-2.0

// Pack variable-length writes into bytes, most significant bit first.
// A write that completes a byte produces byte_valid one clock later. Remaining bits
// start the next byte. Neither port can stall. Pulse flush separately from the last write
// to emit a partial byte one clock later. A simultaneous write is ignored.

`default_nettype none

module bit_writer (
    input  wire        clk,
    input  wire        rst,

    // Append the low wr_n bits, starting with bit wr_n - 1.
    input  wire        wr_valid,
    input  wire  [3:0] wr_n,         // 1..8
    input  wire  [7:0] wr_data,

    // Pad a partial byte with zeros. An empty buffer produces no output.
    input  wire        flush,

    // Consume every valid byte.
    output logic       byte_valid,
    output logic [7:0] byte_data
);

    // Bit 15 is the oldest pending bit. Unused bits are zero.
    logic [15:0] accum;
    logic [3:0]  count;

    // ---- Append ----
    // Align the incoming field immediately below the pending bits.
    logic [15:0] masked_in;
    logic [15:0] combined_accum;
    logic [4:0]  combined_count;

    always_comb begin
        logic [7:0]  mask;
        logic [4:0]  shamt;
        if (wr_valid) begin
            mask           = 8'((1 <<< wr_n) - 1);
            shamt          = 5'd16 - 5'(count) - 5'(wr_n);
            masked_in      = 16'(wr_data & mask) <<< shamt;
            combined_accum = accum | masked_in;
            combined_count = 5'(count) + 5'(wr_n);
        end else begin
            mask           = 8'h00;
            shamt          = 5'd0;
            masked_in      = 16'h0000;
            combined_accum = accum;
            combined_count = 5'(count);
        end
    end

    // ---- Byte selection ----
    // Seven pending bits and eight incoming bits can complete at most one byte.
    logic        emit;
    logic [15:0] post_accum;
    logic [3:0]  post_count;
    logic [7:0]  emit_byte;

    always_comb begin
        if (combined_count >= 5'd8) begin
            emit       = 1'b1;
            emit_byte  = combined_accum[15:8];
            post_accum = combined_accum << 8;
            post_count = 4'(combined_count - 5'd8);
        end else begin
            emit       = 1'b0;
            emit_byte  = 8'h00;
            post_accum = combined_accum;
            post_count = 4'(combined_count);
        end
    end

    // Flush uses the pending bits alone. The empty positions supply the padding.
    logic flush_emit;
    logic [7:0] flush_byte;
    always_comb begin
        flush_emit = flush && (count != 4'd0);
        flush_byte = accum[15:8];
    end

    always_ff @(posedge clk) begin
        if (rst) begin
            accum         <= 16'h0000;
            count         <= 4'd0;
            byte_valid    <= 1'b0;
            byte_data     <= 8'h00;
        end else if (flush) begin
            byte_valid <= flush_emit;
            byte_data  <= flush_byte;
            accum      <= 16'h0000;
            count      <= 4'd0;
        end else begin
            accum      <= post_accum;
            count      <= post_count;
            byte_valid <= emit;
            byte_data  <= emit_byte;
        end
    end
endmodule

`default_nettype wire
