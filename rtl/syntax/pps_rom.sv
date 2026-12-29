// Copyright 2026 Mark Gajevskis
// SPDX-License-Identifier: Apache-2.0

// pps_rom emits the H.264 picture parameter set (PPS) payload, including trailing bits.
// PPS zero selects sequence zero, CAVLC, one slice group, one active reference per list,
// no weighting and deblocking controls in the slice header.
//
// Pulse start while idle or on done with qp in 0..51 and chroma_qp_offset in -12..12.
// Take three to five consecutive bytes starting one clock later. With offset zero,
// QP 19..33 gives done at clock 11 and other QPs at clock 12. Count acceptance as zero.

`default_nettype none

module pps_rom (
    input  wire              clk,
    input  wire              rst,
    input  wire              start,
    input  wire [5:0]        qp,
    input  wire signed [4:0] chroma_qp_offset,

    // One-clock completion pulse, eight clocks after the last valid byte.
    output logic             done,
    output logic             wr_valid,
    output logic [7:0]       wr_data
);

    // Build two independent constant tables. Each entry holds the leading zero count
    // and a left-aligned se(v) with its fixed suffix. The QP code ends with se(0).
    // The offset code ends with the three PPS flags and the stop bit.
    function automatic logic [17:0] code(input int value, input bit last);
        int unsigned word, zeros, length;
        word = value > 0 ? 2 * value : 1 - 2 * value;
        zeros = 0;
        for (int i = 1; i <= 5; i++)
            if (word[i]) zeros = i;
        length = 2 * zeros + 1 + (last ? 4 : 1);
        word = last ? (word << 4) | 9 : (word << 1) | 1;
        return {zeros[2:0], word[14:0] << (15 - length)};
    endfunction

    wire [17:0] qp_codes [64];
    wire [17:0] offset_codes [32];
    for (genvar q = 0; q < 64; q++) begin : g_qp
        assign qp_codes[q] = code(q <= 51 ? q - 26 : 0, 0);
    end
    for (genvar c = 0; c < 32; c++) begin : g_offset
        assign offset_codes[c] = code(c < 16 ? c : c - 32, 1);
    end

    // After CE and two zero bits, the first code with suffix takes 2 + 2*qz bits.
    // The whole tail takes 9 + 2*(qz + cz) bits, rounded up to a byte.
    logic [2:0] qz, cz;
    logic [14:0] qbits, cbits;
    wire [3:0] zeros = {1'b0, qz} + {1'b0, cz};
    wire [3:0] bytes = 4'd3 + {2'd0, zeros[3:2]};
    wire [31:0] tail = {2'b0, qbits, 15'b0} | ({4'b0, cbits, 13'b0} >> {qz, 1'b0});

    logic [3:0] cnt_q, cnt_n;    // Zero denotes idle.
    logic accept, valid_n;
    logic [7:0] byte_n;
    always_comb begin
        done = cnt_q == bytes + 4'd8;
        accept = start && ((cnt_q == 4'd0) || done);
        if (accept)
            cnt_n = 4'd1;
        else if ((cnt_q == 4'd0) || done)
            cnt_n = 4'd0;
        else
            cnt_n = cnt_q + 4'd1;
        unique case (cnt_n)
            4'd1:    byte_n = 8'hCE;
            4'd2:    byte_n = tail[31:24];
            4'd3:    byte_n = tail[23:16];
            4'd4:    byte_n = tail[15:8];
            4'd5:    byte_n = tail[7:0];
            default: byte_n = 8'h00;
        endcase
        valid_n = (cnt_n != 4'd0) && (cnt_n <= bytes);
    end

    always_ff @(posedge clk) begin
        if (rst) begin
            {qz, qbits} <= '0;
            {cz, cbits} <= '0;
            cnt_q    <= 4'd0;
            wr_valid <= 1'b0;
            wr_data  <= 8'h00;
        end else begin
            if (accept) begin
                {qz, qbits} <= qp_codes[qp];
                {cz, cbits} <= offset_codes[$unsigned(chroma_qp_offset)];
            end
            cnt_q    <= cnt_n;
            wr_valid <= valid_n;
            wr_data  <= byte_n;
        end
    end
endmodule

`default_nettype wire
