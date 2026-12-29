// Copyright 2026 Mark Gajevskis
// SPDX-License-Identifier: Apache-2.0

// H.264 clause 8.5.8 and Table 8-15. Map each side of a filter boundary separately.
package chroma_qp_pkg;
    function automatic logic [5:0] map_qp(input logic [5:0] qp_y, input logic signed [4:0] offset);
        logic signed [6:0] sum;
        logic [5:0] index_qp;
        // The largest sum is 51 + 12.
        sum = $signed({1'b0, qp_y}) + {{2{offset[4]}}, offset};
        index_qp = sum < 0 ? 6'd0 : sum > 51 ? 6'd51 : sum[5:0];
        case (index_qp)
            6'd30: map_qp = 6'd29;  6'd31: map_qp = 6'd30;
            6'd32: map_qp = 6'd31;  6'd33: map_qp = 6'd32;
            6'd34: map_qp = 6'd32;  6'd35: map_qp = 6'd33;
            6'd36: map_qp = 6'd34;  6'd37: map_qp = 6'd34;
            6'd38: map_qp = 6'd35;  6'd39: map_qp = 6'd35;
            6'd40: map_qp = 6'd36;  6'd41: map_qp = 6'd36;
            6'd42: map_qp = 6'd37;  6'd43: map_qp = 6'd37;
            6'd44: map_qp = 6'd37;  6'd45: map_qp = 6'd38;
            6'd46: map_qp = 6'd38;  6'd47: map_qp = 6'd38;
            6'd48: map_qp = 6'd39;  6'd49: map_qp = 6'd39;
            6'd50: map_qp = 6'd39;  6'd51: map_qp = 6'd39;
            default: map_qp = index_qp;
        endcase
    endfunction
endpackage
