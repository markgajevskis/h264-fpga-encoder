// Copyright 2026 Mark Gajevskis
// SPDX-License-Identifier: Apache-2.0

// Encode an unsigned value as H.264 ue(v) using combinational logic.
// If the highest set bit of value + 1 is at index k, prefix its binary representation
// with k zeros. Read the low 2*k + 1 bits of code in the same clock, highest bit first.

`default_nettype none

module expgolomb_ue #(
    parameter int VAL_W  = 16,                       // unsigned input width
    parameter int CODE_W = 2 * VAL_W + 1             // max code length
) (
    // The input is the unsigned syntax element.
    input  wire  [VAL_W-1:0]  value,
    // The length includes the leading zeros and must fit in six bits.
    output logic [5:0]        n_bits,
    output logic [CODE_W-1:0] code
);

    // Keep the carry when every input bit is set.
    logic [VAL_W:0] code_num;
    always_comb code_num = (VAL_W+1)'(value) + (VAL_W+1)'(1);

    // The last match gives the number of prefix zeros.
    logic [5:0] msb_idx;
    always_comb begin
        msb_idx = 6'd0;
        for (int b = 0; b <= VAL_W; b++) begin
            if (code_num[b]) msb_idx = 6'(b);
        end
    end

    always_comb begin
        n_bits = (msb_idx <<< 1) + 6'd1;
        code   = CODE_W'(code_num);
    end
endmodule

`default_nettype wire
