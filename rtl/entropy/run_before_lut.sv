// Copyright 2026 Mark Gajevskis
// SPDX-License-Identifier: Apache-2.0

// Look up the CAVLC run_before code for the zeros preceding a non-zero level (H.264 Table 9-10).
// Seven or more remaining zeros share one column. The lookup is combinational.
`default_nettype none

module run_before_lut (
    // Supply 1..14 remaining zeros and a run in 0..zeros_left.
    input  wire  [3:0] zeros_left,
    input  wire  [3:0] run,
    // The low n_bits bits hold the code. A missing entry gives length zero.
    output logic [4:0] n_bits,
    output logic [15:0] code
);

    logic [7:0] entry;
    logic       entry_valid;
    logic [2:0] zl_col;
    always_comb begin
        if (zeros_left >= 4'd7)  zl_col = 3'd6;
        else                     zl_col = 3'(zeros_left - 4'd1);
    end

    // Each entry packs length minus one above four code bits.
    always_comb begin
        entry = 8'd0;
        case ({zl_col, run})
            {3'd0, 4'd0}: entry = 8'h01;
            {3'd0, 4'd1}: entry = 8'h00;
            {3'd1, 4'd0}: entry = 8'h01;
            {3'd1, 4'd1}: entry = 8'h11;
            {3'd1, 4'd2}: entry = 8'h10;
            {3'd2, 4'd0}: entry = 8'h13;
            {3'd2, 4'd1}: entry = 8'h12;
            {3'd2, 4'd2}: entry = 8'h11;
            {3'd2, 4'd3}: entry = 8'h10;
            {3'd3, 4'd0}: entry = 8'h13;
            {3'd3, 4'd1}: entry = 8'h12;
            {3'd3, 4'd2}: entry = 8'h11;
            {3'd3, 4'd3}: entry = 8'h21;
            {3'd3, 4'd4}: entry = 8'h20;
            {3'd4, 4'd0}: entry = 8'h13;
            {3'd4, 4'd1}: entry = 8'h12;
            {3'd4, 4'd2}: entry = 8'h23;
            {3'd4, 4'd3}: entry = 8'h22;
            {3'd4, 4'd4}: entry = 8'h21;
            {3'd4, 4'd5}: entry = 8'h20;
            {3'd5, 4'd0}: entry = 8'h13;
            {3'd5, 4'd1}: entry = 8'h20;
            {3'd5, 4'd2}: entry = 8'h21;
            {3'd5, 4'd3}: entry = 8'h23;
            {3'd5, 4'd4}: entry = 8'h22;
            {3'd5, 4'd5}: entry = 8'h25;
            {3'd5, 4'd6}: entry = 8'h24;
            {3'd6, 4'd0}: entry = 8'h27;
            {3'd6, 4'd1}: entry = 8'h26;
            {3'd6, 4'd2}: entry = 8'h25;
            {3'd6, 4'd3}: entry = 8'h24;
            {3'd6, 4'd4}: entry = 8'h23;
            {3'd6, 4'd5}: entry = 8'h22;
            {3'd6, 4'd6}: entry = 8'h21;
            {3'd6, 4'd7}: entry = 8'h31;
            {3'd6, 4'd8}: entry = 8'h41;
            {3'd6, 4'd9}: entry = 8'h51;
            {3'd6, 4'd10}: entry = 8'h61;
            {3'd6, 4'd11}: entry = 8'h71;
            {3'd6, 4'd12}: entry = 8'h81;
            {3'd6, 4'd13}: entry = 8'h91;
            {3'd6, 4'd14}: entry = 8'ha1;
            default: ;
        endcase
    end

    always_comb begin
        entry_valid = (zeros_left != 4'd0) &&
                      (((zeros_left < 4'd7) && (run <= zeros_left)) ||
                       ((zeros_left >= 4'd7) && (run <= 4'd14)));
        n_bits = 5'd0;
        code   = 16'd0;
        if (entry_valid) begin
            n_bits = {1'b0, entry[7:4]} + 5'd1;
            code   = {12'd0, entry[3:0]};
        end
    end
endmodule

`default_nettype wire
