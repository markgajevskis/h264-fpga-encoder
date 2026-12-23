// Copyright 2026 Mark Gajevskis
// SPDX-License-Identifier: Apache-2.0

// pps_rom emits the H.264 picture parameter set (PPS) payload, including trailing bits.
// PPS zero selects sequence zero, CAVLC, one slice group, one active reference per list,
// no weighting, zero chroma QP offset and deblocking controls in the slice header.
// Only pic_init_qp_minus26 varies. The first byte is CE and qp selects the remaining bytes.
//
// Pulse start while idle or on done with qp in 0..51. The first byte is valid one clock later.
// Take one byte per clock without stalls. QP 19..33 gives three bytes and done at clock 11.
// Other QPs give four bytes and done at clock 12. Count the accepting clock as zero.

`default_nettype none

module pps_rom (
    // Rising-edge clock and synchronous reset.
    input  wire        clk,
    input  wire        rst,

    // The accepted start samples the initial QP.
    input  wire        start,
    input  wire  [5:0] qp,

    // One-clock completion pulse, eight clocks after the last valid byte.
    output logic       done,

    // Unescaped payload in transmission order.
    output logic       wr_valid,
    output logic [7:0] wr_data
);

    // ---- Table construction ----
    // After CE, pack two zero bits, the signed Exp-Golomb code for qp - 26, the fixed
    // fields 11100 and the stop bit. Align to the high end of 24 bits with zero padding.
    // Codes of nine bits or more need all three tail bytes. Bit 24 records this choice.
    function automatic logic [24:0] tail_for_qp(input int qp_value);
        int v, code_num, msb, len, n;
        logic [23:0] bits;
        v = qp_value - 26;
        code_num = (v > 0) ? (2 * v - 1) : (-2 * v);
        msb = 0;
        for (int b = 0; b < 8; b++)
            if (((code_num + 1) >> b) % 2 == 1) msb = b;
        len = 2 * msb + 1;
        n = 2 + len + 6;
        bits = 24'(code_num + 1);
        bits = (bits << 6) | 24'b111001;
        bits = bits << (24 - n);
        return {len >= 9, bits};
    endfunction

    function automatic logic [64*25-1:0] tail_table();
        logic [64*25-1:0] t;
        t = '0;
        for (int q = 0; q < 64; q++)
            t[q*25 +: 25] = tail_for_qp(q);
        return t;
    endfunction
    localparam logic [64*25-1:0] TAILS = tail_table();

    // Split the constant into 64 entries so the six-bit QP selects one complete tail.
    logic [24:0] tails [64];
    always_comb begin
        for (int q = 0; q < 64; q++)
            tails[q] = TAILS[q*25 +: 25];
    end

    // ---- Byte sequence ----
    // Count past the last byte to signal completion separately from the write stream.
    logic [5:0] qp_q;
    logic [3:0] cnt_q, cnt_n;    // Zero denotes idle.
    logic [24:0] tail;
    logic accept, valid_n;
    logic [7:0] byte_n;
    always_comb begin
        tail = tails[qp_q];
        done = (cnt_q == (tail[24] ? 4'd12 : 4'd11));
        accept = start && ((cnt_q == 4'd0) || done);
        if (accept)
            cnt_n = 4'd1;
        else if ((cnt_q == 4'd0) || done)
            cnt_n = 4'd0;
        else
            cnt_n = cnt_q + 4'd1;
        // The fixed first byte can load on the same edge that captures qp.
        unique case (cnt_n)
            4'd1:    byte_n = 8'hCE;
            4'd2:    byte_n = tail[23:16];
            4'd3:    byte_n = tail[15:8];
            4'd4:    byte_n = tail[7:0];
            default: byte_n = 8'h00;
        endcase
        valid_n = (cnt_n != 4'd0) && (cnt_n <= (tail[24] ? 4'd4 : 4'd3));
    end

    always_ff @(posedge clk) begin
        if (rst) begin
            qp_q     <= 6'd0;
            cnt_q    <= 4'd0;
            wr_valid <= 1'b0;
            wr_data  <= 8'h00;
        end else begin
            if (accept)
                qp_q <= qp;
            cnt_q    <= cnt_n;
            wr_valid <= valid_n;
            wr_data  <= byte_n;
        end
    end
endmodule

`default_nettype wire
