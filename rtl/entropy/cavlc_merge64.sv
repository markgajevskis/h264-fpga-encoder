// Copyright 2026 Mark Gajevskis
// SPDX-License-Identifier: Apache-2.0

// Pack CAVLC codewords into writes of up to eight bits, most significant bit first.
// A two-entry queue feeds a 64-bit accumulator. With both empty and no stalls, a word
// accepted at c that contains a full byte gives its first write at c+3.
// Hold flush after the last input until empty. The last write can coincide with empty.

`default_nettype none

module cavlc_merge64 (
    input  wire        clk,
    input  wire        rst,

    // Hold length (0..32) and right-aligned value until accepted. Clear all unused high bits.
    input  wire        in_valid,
    output logic       in_ready,
    input  wire [5:0]  in_length,
    input  wire [31:0] in_value,

    // Flush sends the last one to seven bits without padding once the queue drains.
    input  wire        flush,
    output logic       empty,

    // drain_stall prevents a write next clock. Always consume the current wr_valid beat.
    input  wire        drain_stall,
    output logic       wr_valid,
    output logic [3:0] wr_n,
    output logic [7:0] wr_data
);

    localparam int BUF_W = 64;
    localparam int MAX_WORD_W = 32;

    logic [1:0] skid_count_q, skid_count_n;
    logic [5:0] skid0_length_q, skid0_length_n;
    logic [5:0] skid1_length_q, skid1_length_n;
    logic [31:0] skid0_value_q, skid0_value_n;
    logic [31:0] skid1_value_q, skid1_value_n;

    logic [BUF_W-1:0] buffer_q, buffer_n;
    logic [6:0] fill_q, fill_n;
    logic wr_valid_n;
    logic [3:0] wr_n_n;
    logic [7:0] wr_data_n;

    logic pop_skid;
    logic push_skid;
    logic drain_byte;
    logic [6:0] fill_after_drain;

    // ---- Capacity ----
    // Drain only bits already in the accumulator. An append can use the space freed on this edge.
    always_comb drain_byte = (fill_q >= 7'd8) && !drain_stall;
    always_comb fill_after_drain = drain_byte ? (fill_q - 7'd8) : fill_q;

    // Reserve room for the longest word so the length need not feed the capacity test.
    always_comb pop_skid = (skid_count_q != 2'd0) &&
                           (fill_after_drain <=
                            7'(BUF_W - MAX_WORD_W));
    // A full queue can accept another word one clock after a pop.
    always_comb in_ready = (skid_count_q < 2'd2);
    always_comb push_skid = in_valid && in_ready;
    always_comb empty = (skid_count_q == 2'd0) && (fill_q == 7'd0);

    // ---- Drain and append ----
    // The oldest bit occupies the top of the accumulator. A partial write is right-aligned.
    always_comb begin
        logic [BUF_W-1:0] drained_buffer;
        logic [BUF_W-1:0] positioned_word;
        logic tail_flush;

        skid_count_n   = skid_count_q;
        skid0_length_n = skid0_length_q;
        skid1_length_n = skid1_length_q;
        skid0_value_n  = skid0_value_q;
        skid1_value_n  = skid1_value_q;
        buffer_n       = buffer_q;
        fill_n         = fill_q;
        wr_valid_n     = 1'b0;
        wr_n_n         = 4'd0;
        wr_data_n      = 8'd0;

        drained_buffer = drain_byte ? (buffer_q << 8) : buffer_q;
        positioned_word = '0;
        tail_flush = flush && !drain_stall && !push_skid &&
                     (skid_count_q == 2'd0) &&
                     (fill_q != 7'd0) && (fill_q < 7'd8);

        if (drain_byte) begin
            wr_valid_n = 1'b1;
            wr_n_n     = 4'd8;
            wr_data_n  = buffer_q[BUF_W-1 -: 8];
            buffer_n   = drained_buffer;
            fill_n     = fill_after_drain;
        end

        if (pop_skid) begin
            if (skid0_length_q != 6'd0) begin
                positioned_word = BUF_W'(skid0_value_q) <<
                    (7'(BUF_W) - fill_after_drain -
                     7'(skid0_length_q));
                // A flush clears only the count. Overwrite all bits on the first append.
                if (fill_after_drain == 7'd0)
                    buffer_n = positioned_word;
                else
                    buffer_n = drained_buffer | positioned_word;
                fill_n = fill_after_drain + 7'(skid0_length_q);
            end
            if (skid_count_q == 2'd2) begin
                skid0_length_n = skid1_length_q;
                skid0_value_n  = skid1_value_q;
            end
            skid_count_n = skid_count_q - 2'd1;
        end

        // With one entry queued, a simultaneous pop and push replaces the head.
        if (push_skid) begin
            if (skid_count_n == 2'd0) begin
                skid0_length_n = in_length;
                skid0_value_n  = in_value;
            end else begin
                skid1_length_n = in_length;
                skid1_value_n  = in_value;
            end
            skid_count_n = skid_count_n + 2'd1;
        end

        if (tail_flush) begin
            wr_valid_n = 1'b1;
            wr_n_n     = 4'(fill_q);
            wr_data_n  = 8'(buffer_q[BUF_W-1 -: 8] >>
                            (4'd8 - 4'(fill_q)));
            fill_n     = 7'd0;
        end
    end

    always_ff @(posedge clk) begin
        if (rst) begin
            skid_count_q   <= 2'd0;
            skid0_length_q <= 6'd0;
            skid1_length_q <= 6'd0;
            skid0_value_q  <= 32'd0;
            skid1_value_q  <= 32'd0;
            buffer_q       <= '0;
            fill_q         <= 7'd0;
            wr_valid       <= 1'b0;
            wr_n           <= 4'd0;
            wr_data        <= 8'd0;
        end else begin
            skid_count_q   <= skid_count_n;
            skid0_length_q <= skid0_length_n;
            skid1_length_q <= skid1_length_n;
            skid0_value_q  <= skid0_value_n;
            skid1_value_q  <= skid1_value_n;
            buffer_q       <= buffer_n;
            fill_q         <= fill_n;
            wr_valid       <= wr_valid_n;
            wr_n           <= wr_n_n;
            wr_data        <= wr_data_n;
        end
    end
endmodule

`default_nettype wire
