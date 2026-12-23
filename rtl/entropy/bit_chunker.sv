// Copyright 2026 Mark Gajevskis
// SPDX-License-Identifier: Apache-2.0

// Split a code into writes of up to eight bits, most significant bit first.
// Pulse start at c with the code and length. Writes begin at c+2 and continue without gaps
// or stalls. done accompanies the last write. For length zero, done pulses at c+1 without a write.
// Wait for done before starting another code. An earlier start replaces the pending bits.

`default_nettype none

module bit_chunker #(
    localparam int CODE_W = 28,
    localparam int N_W = 5
) (
    input  wire        clk,
    input  wire        rst,

    // The low n bits hold the code.
    input  wire        start,
    input  wire  [N_W-1:0] n,            // 0..CODE_W
    input  wire  [CODE_W-1:0] code,      // right-aligned

    // Take the low wr_n bits on every wr_valid clock.
    output logic       done,
    output logic       wr_valid,
    output logic [3:0] wr_n,
    output logic [7:0] wr_data
);

    // Align the first bit with the top of the shift register.
    localparam int BUF_W = CODE_W + 8;

    logic [BUF_W-1:0] buffer;
    logic [N_W-1:0]   remaining;

    logic [3:0] chunk;
    always_comb begin
        if (remaining >= N_W'(8))
            chunk = 4'd8;
        else
            chunk = remaining[3:0];
    end

    always_ff @(posedge clk) begin
        if (rst) begin
            buffer    <= '0;
            remaining <= '0;
            wr_valid  <= 1'b0;
            wr_n      <= 4'd0;
            wr_data   <= 8'h00;
            done      <= 1'b0;
        end else if (start) begin
            buffer    <= BUF_W'(code) <<< (BUF_W - int'(n));
            remaining <= n;
            wr_valid  <= 1'b0;
            wr_n      <= 4'd0;
            wr_data   <= 8'h00;
            done      <= (n == '0);
        end else if (remaining != '0) begin
            wr_valid  <= 1'b1;
            wr_n      <= chunk;
            wr_data   <= 8'(buffer >> (BUF_W - int'(chunk)));
            buffer    <= buffer <<< chunk;
            remaining <= remaining - N_W'(chunk);
            done      <= (remaining <= N_W'(8));
        end else begin
            wr_valid <= 1'b0;
            wr_n     <= 4'd0;
            wr_data  <= 8'h00;
            done     <= 1'b0;
        end
    end
endmodule

`default_nettype wire
