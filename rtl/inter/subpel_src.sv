// Copyright 2026 Mark Gajevskis
// SPDX-License-Identifier: Apache-2.0

// Buffer the source luma of two macroblocks so the SAD array can read a full row per clock.
// Pulse copy_start with the source slot and destination buffer. Keep the source available for
// 64 consecutive reads starting one clock later. Each read returns four samples one clock later.
// The fourth word completes each row. After 66 clocks copy_done pulses and the buffer is valid.
// Wait for completion before starting another copy. Clear or registered reset cancels the copy,
// suppresses a pending row write and invalidates both buffers.
`default_nettype none

module subpel_src #(
) (
    input  wire         clk,
    input  wire         rst,
    // Clear takes effect at the picture boundary without the reset delay.
    input  wire         clear,
    // Starting a copy invalidates only its destination.
    input  wire         copy_start,
    input  wire [1:0]   copy_slot,
    input  wire         copy_buf,
    output logic        copy_done,
    output logic [1:0]  buf_valid,
    // Read luma in raster order with the leftmost sample in the low byte.
    output logic [1:0]  current_rd_slot,
    output logic [3:0]  current_rd_row,
    output logic [3:0]  current_rd_first,
    input  wire  [31:0] current_rd_data,
    // One clock later, byte c holds column c. rd_ok reports validity at the read address clock.
    input  wire         rd_buf,
    input  wire  [3:0]  rd_row,
    output logic [127:0] rd_data,
    output logic        rd_ok
);
    logic copy_busy;

    (* keep = "true" *) logic rst_q;
    always_ff @(posedge clk) rst_q <= rst;
    wire  abort = rst_q || clear;

    // ---- Copy and row assembly ----
    // Delay the word index to match the synchronous source memory.
    logic       reading_q;
    logic [5:0] read_k_q;       // Row in bits 5..2, word column in bits 1..0.
    logic       buf_q;
    logic       word_v_q;       // copy_word holds read word_k_q
    logic [5:0] word_k_q;
    wire [31:0] copy_word = current_rd_data;
    logic [95:0] asm_q;
    wire        row_last = word_v_q && word_k_q == 6'd63;

    always_ff @(posedge clk) begin
        if (abort) begin
            reading_q <= 1'b0;
            read_k_q <= '0;
            buf_q <= 1'b0;
            word_v_q <= 1'b0;
            word_k_q <= '0;
            asm_q <= '0;
            copy_busy <= 1'b0;
            copy_done <= 1'b0;
            buf_valid <= 2'b00;
            current_rd_slot <= '0;
        end else begin
            copy_done <= row_last;
            if (row_last) begin
                buf_valid[buf_q] <= 1'b1;
                copy_busy <= 1'b0;
            end
            word_v_q <= reading_q;
            word_k_q <= read_k_q;
            if (word_v_q) asm_q <= {copy_word, asm_q[95:32]};
            if (copy_start && !copy_busy) begin
                reading_q <= 1'b1;
                read_k_q <= '0;
                buf_q <= copy_buf;
                current_rd_slot <= copy_slot;
                buf_valid[copy_buf] <= 1'b0;
                copy_busy <= 1'b1;
            end else if (reading_q) begin
                read_k_q <= read_k_q + 6'd1;
                if (read_k_q == 6'd63) reading_q <= 1'b0;
            end
        end
    end

    assign current_rd_row = read_k_q[5:2];
    assign current_rd_first = {read_k_q[1:0], 2'b00};

    // ---- Row memory ----
    // The first three words come from the shift register, the last directly from the source.
    (* ram_style = "distributed" *) logic [127:0] mem [32];

    always_ff @(posedge clk) begin
        if (word_v_q && word_k_q[1:0] == 2'd3 && !abort) mem[{buf_q, word_k_q[5:2]}] <= {copy_word, asm_q};
    end

    always_ff @(posedge clk) begin
        if (rst_q) begin
            rd_data <= '0;
            rd_ok <= 1'b0;
        end else begin
            rd_data <= mem[{rd_buf, rd_row}];
            rd_ok <= buf_valid[rd_buf] && !clear;
        end
    end

`ifndef SYNTHESIS
    // Check that copies do not overlap.
    always_ff @(posedge clk) begin
        if (!rst && !rst_q && !clear && copy_start && copy_busy)
            $fatal(1, "subpel_src: copy_start while a copy is busy");
    end

`endif
endmodule

`default_nettype wire
