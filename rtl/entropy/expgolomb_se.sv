// Copyright 2026 Mark Gajevskis
// SPDX-License-Identifier: Apache-2.0

// Encode a signed value as H.264 se(v) using combinational logic.
// Map 0, 1, -1, 2, -2, ... to consecutive unsigned numbers and apply Exp-Golomb coding.
// Read the low n_bits bits of code in the same clock, highest bit first.

`default_nettype none

module expgolomb_se #(
    parameter int VAL_W  = 16,                       // signed input width
    parameter int CODE_W = 2 * (VAL_W + 1) + 1       // covers worst-case codeNum
) (
    // Signed syntax element.
    input  wire  signed [VAL_W-1:0] value,
    // The length includes the leading zeros and must fit in six bits.
    output logic        [5:0]       n_bits,
    output logic        [CODE_W-1:0] code
);

    // Twice the magnitude of the most negative input needs one extra bit.
    logic [VAL_W:0] code_num_in;
    always_comb begin
        if (value > 0)
            code_num_in = (VAL_W+1)'(value) <<< 1;
        else
            code_num_in = (VAL_W+1)'(-value) <<< 1;
        if (value > 0)
            code_num_in = code_num_in - (VAL_W+1)'(1);
    end

    // The highest set bit of codeNum + 1 gives the number of prefix zeros.
    logic [VAL_W+1:0] cn_plus_1;
    always_comb cn_plus_1 = (VAL_W+2)'(code_num_in) + (VAL_W+2)'(1);

    logic [5:0] msb_idx;
    always_comb begin
        msb_idx = 6'd0;
        for (int b = 0; b <= VAL_W + 1; b++) begin
            if (cn_plus_1[b]) msb_idx = 6'(b);
        end
    end

    always_comb begin
        n_bits = (msb_idx <<< 1) + 6'd1;
        code   = CODE_W'(cn_plus_1);
    end
endmodule

`default_nettype wire
