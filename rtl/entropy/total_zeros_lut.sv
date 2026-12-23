// Copyright 2026 Mark Gajevskis
// SPDX-License-Identifier: Apache-2.0

// Look up the H.264 CAVLC total_zeros code in the same clock as the input counts.
// Count zeros before the last non-zero level in scan order. Omit this field for empty or full blocks.
`default_nettype none

module total_zeros_lut (
    // Only 4:2:0 chroma DC uses the short table. Chroma AC shares the luma table.
    input  wire        is_chroma_dc,
    input  wire  [4:0] total_coeff,
    input  wire  [3:0] total_zeros,  // 0..15
    // The low n_bits bits hold the code. A missing entry gives length zero.
    output logic [4:0] n_bits,
    output logic [15:0] code
);

    logic [7:0] entry;
    logic       entry_valid;

    // Each entry packs length minus one above four code bits.
    always_comb begin
        entry = 8'd0;
        case (is_chroma_dc)
            1'b0: begin  // Blocks of 15 or 16 coefficients.
                case ({total_coeff, total_zeros})
                    {5'd1, 4'd0}: entry = 8'h01;
                    {5'd1, 4'd1}: entry = 8'h23;
                    {5'd1, 4'd2}: entry = 8'h22;
                    {5'd1, 4'd3}: entry = 8'h33;
                    {5'd1, 4'd4}: entry = 8'h32;
                    {5'd1, 4'd5}: entry = 8'h43;
                    {5'd1, 4'd6}: entry = 8'h42;
                    {5'd1, 4'd7}: entry = 8'h53;
                    {5'd1, 4'd8}: entry = 8'h52;
                    {5'd1, 4'd9}: entry = 8'h63;
                    {5'd1, 4'd10}: entry = 8'h62;
                    {5'd1, 4'd11}: entry = 8'h73;
                    {5'd1, 4'd12}: entry = 8'h72;
                    {5'd1, 4'd13}: entry = 8'h83;
                    {5'd1, 4'd14}: entry = 8'h82;
                    {5'd1, 4'd15}: entry = 8'h81;
                    {5'd2, 4'd0}: entry = 8'h27;
                    {5'd2, 4'd1}: entry = 8'h26;
                    {5'd2, 4'd2}: entry = 8'h25;
                    {5'd2, 4'd3}: entry = 8'h24;
                    {5'd2, 4'd4}: entry = 8'h23;
                    {5'd2, 4'd5}: entry = 8'h35;
                    {5'd2, 4'd6}: entry = 8'h34;
                    {5'd2, 4'd7}: entry = 8'h33;
                    {5'd2, 4'd8}: entry = 8'h32;
                    {5'd2, 4'd9}: entry = 8'h43;
                    {5'd2, 4'd10}: entry = 8'h42;
                    {5'd2, 4'd11}: entry = 8'h53;
                    {5'd2, 4'd12}: entry = 8'h52;
                    {5'd2, 4'd13}: entry = 8'h51;
                    {5'd2, 4'd14}: entry = 8'h50;
                    {5'd3, 4'd0}: entry = 8'h35;
                    {5'd3, 4'd1}: entry = 8'h27;
                    {5'd3, 4'd2}: entry = 8'h26;
                    {5'd3, 4'd3}: entry = 8'h25;
                    {5'd3, 4'd4}: entry = 8'h34;
                    {5'd3, 4'd5}: entry = 8'h33;
                    {5'd3, 4'd6}: entry = 8'h24;
                    {5'd3, 4'd7}: entry = 8'h23;
                    {5'd3, 4'd8}: entry = 8'h32;
                    {5'd3, 4'd9}: entry = 8'h43;
                    {5'd3, 4'd10}: entry = 8'h42;
                    {5'd3, 4'd11}: entry = 8'h51;
                    {5'd3, 4'd12}: entry = 8'h41;
                    {5'd3, 4'd13}: entry = 8'h50;
                    {5'd4, 4'd0}: entry = 8'h43;
                    {5'd4, 4'd1}: entry = 8'h27;
                    {5'd4, 4'd2}: entry = 8'h35;
                    {5'd4, 4'd3}: entry = 8'h34;
                    {5'd4, 4'd4}: entry = 8'h26;
                    {5'd4, 4'd5}: entry = 8'h25;
                    {5'd4, 4'd6}: entry = 8'h24;
                    {5'd4, 4'd7}: entry = 8'h33;
                    {5'd4, 4'd8}: entry = 8'h23;
                    {5'd4, 4'd9}: entry = 8'h32;
                    {5'd4, 4'd10}: entry = 8'h42;
                    {5'd4, 4'd11}: entry = 8'h41;
                    {5'd4, 4'd12}: entry = 8'h40;
                    {5'd5, 4'd0}: entry = 8'h35;
                    {5'd5, 4'd1}: entry = 8'h34;
                    {5'd5, 4'd2}: entry = 8'h33;
                    {5'd5, 4'd3}: entry = 8'h27;
                    {5'd5, 4'd4}: entry = 8'h26;
                    {5'd5, 4'd5}: entry = 8'h25;
                    {5'd5, 4'd6}: entry = 8'h24;
                    {5'd5, 4'd7}: entry = 8'h23;
                    {5'd5, 4'd8}: entry = 8'h32;
                    {5'd5, 4'd9}: entry = 8'h41;
                    {5'd5, 4'd10}: entry = 8'h31;
                    {5'd5, 4'd11}: entry = 8'h40;
                    {5'd6, 4'd0}: entry = 8'h51;
                    {5'd6, 4'd1}: entry = 8'h41;
                    {5'd6, 4'd2}: entry = 8'h27;
                    {5'd6, 4'd3}: entry = 8'h26;
                    {5'd6, 4'd4}: entry = 8'h25;
                    {5'd6, 4'd5}: entry = 8'h24;
                    {5'd6, 4'd6}: entry = 8'h23;
                    {5'd6, 4'd7}: entry = 8'h22;
                    {5'd6, 4'd8}: entry = 8'h31;
                    {5'd6, 4'd9}: entry = 8'h21;
                    {5'd6, 4'd10}: entry = 8'h50;
                    {5'd7, 4'd0}: entry = 8'h51;
                    {5'd7, 4'd1}: entry = 8'h41;
                    {5'd7, 4'd2}: entry = 8'h25;
                    {5'd7, 4'd3}: entry = 8'h24;
                    {5'd7, 4'd4}: entry = 8'h23;
                    {5'd7, 4'd5}: entry = 8'h13;
                    {5'd7, 4'd6}: entry = 8'h22;
                    {5'd7, 4'd7}: entry = 8'h31;
                    {5'd7, 4'd8}: entry = 8'h21;
                    {5'd7, 4'd9}: entry = 8'h50;
                    {5'd8, 4'd0}: entry = 8'h51;
                    {5'd8, 4'd1}: entry = 8'h31;
                    {5'd8, 4'd2}: entry = 8'h41;
                    {5'd8, 4'd3}: entry = 8'h23;
                    {5'd8, 4'd4}: entry = 8'h13;
                    {5'd8, 4'd5}: entry = 8'h12;
                    {5'd8, 4'd6}: entry = 8'h22;
                    {5'd8, 4'd7}: entry = 8'h21;
                    {5'd8, 4'd8}: entry = 8'h50;
                    {5'd9, 4'd0}: entry = 8'h51;
                    {5'd9, 4'd1}: entry = 8'h50;
                    {5'd9, 4'd2}: entry = 8'h31;
                    {5'd9, 4'd3}: entry = 8'h13;
                    {5'd9, 4'd4}: entry = 8'h12;
                    {5'd9, 4'd5}: entry = 8'h21;
                    {5'd9, 4'd6}: entry = 8'h11;
                    {5'd9, 4'd7}: entry = 8'h41;
                    {5'd10, 4'd0}: entry = 8'h41;
                    {5'd10, 4'd1}: entry = 8'h40;
                    {5'd10, 4'd2}: entry = 8'h21;
                    {5'd10, 4'd3}: entry = 8'h13;
                    {5'd10, 4'd4}: entry = 8'h12;
                    {5'd10, 4'd5}: entry = 8'h11;
                    {5'd10, 4'd6}: entry = 8'h31;
                    {5'd11, 4'd0}: entry = 8'h30;
                    {5'd11, 4'd1}: entry = 8'h31;
                    {5'd11, 4'd2}: entry = 8'h21;
                    {5'd11, 4'd3}: entry = 8'h22;
                    {5'd11, 4'd4}: entry = 8'h01;
                    {5'd11, 4'd5}: entry = 8'h23;
                    {5'd12, 4'd0}: entry = 8'h30;
                    {5'd12, 4'd1}: entry = 8'h31;
                    {5'd12, 4'd2}: entry = 8'h11;
                    {5'd12, 4'd3}: entry = 8'h01;
                    {5'd12, 4'd4}: entry = 8'h21;
                    {5'd13, 4'd0}: entry = 8'h20;
                    {5'd13, 4'd1}: entry = 8'h21;
                    {5'd13, 4'd2}: entry = 8'h01;
                    {5'd13, 4'd3}: entry = 8'h11;
                    {5'd14, 4'd0}: entry = 8'h10;
                    {5'd14, 4'd1}: entry = 8'h11;
                    {5'd14, 4'd2}: entry = 8'h01;
                    {5'd15, 4'd0}: entry = 8'h00;
                    {5'd15, 4'd1}: entry = 8'h01;
                    default: ;
                endcase
            end
            1'b1: begin  // Four chroma DC coefficients.
                case ({total_coeff, total_zeros})
                    {5'd1, 4'd0}: entry = 8'h01;
                    {5'd1, 4'd1}: entry = 8'h11;
                    {5'd1, 4'd2}: entry = 8'h21;
                    {5'd1, 4'd3}: entry = 8'h20;
                    {5'd2, 4'd0}: entry = 8'h01;
                    {5'd2, 4'd1}: entry = 8'h11;
                    {5'd2, 4'd2}: entry = 8'h10;
                    {5'd3, 4'd0}: entry = 8'h01;
                    {5'd3, 4'd1}: entry = 8'h00;
                    default: ;
                endcase
            end
            default: ;
        endcase
    end

    always_comb begin
        if (is_chroma_dc) begin
            entry_valid = (total_coeff >= 5'd1) &&
                          (total_coeff <= 5'd3) &&
                          ({1'b0, total_zeros} <= (5'd4 - total_coeff));
        end else begin
            entry_valid = (total_coeff >= 5'd1) &&
                          (total_coeff <= 5'd15) &&
                          ({1'b0, total_zeros} <= (5'd16 - total_coeff));
        end
        n_bits = 5'd0;
        code   = 16'd0;
        if (entry_valid) begin
            n_bits = {1'b0, entry[7:4]} + 5'd1;
            code   = {12'd0, entry[3:0]};
        end
    end
endmodule

`default_nettype wire
