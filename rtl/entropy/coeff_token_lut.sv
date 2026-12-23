// Copyright 2026 Mark Gajevskis
// SPDX-License-Identifier: Apache-2.0

// Encode the non-zero count and up to three trailing unit levels as H.264 CAVLC coeff_token.
// The neighbour count nC selects a variable-length table or the six-bit code for nC >= 8.
// The lookup and fixed-length calculation are combinational.
`default_nettype none

module coeff_token_lut (
    // nc_sel 0..3 means nC of 0..1, 2..3, 4..7 or >=8 respectively. Use 4 for chroma DC.
    input  wire  [2:0] nc_sel,
    input  wire  [4:0] total_coeff,    // 0..4 for chroma DC, otherwise 0..16
    input  wire  [1:0] trailing_ones,
    // The low n_bits bits hold the code. A missing entry gives length zero.
    output logic [4:0] n_bits,
    output logic [15:0] code
);

    logic [7:0] entry;
    logic       entry_valid;

    // Each variable-length entry packs length minus one above four code bits.
    always_comb begin
        entry = 8'd0;
        case ({nc_sel, total_coeff, trailing_ones})
            // nC = 0..1
            {3'd0, 5'd0, 2'd0}: entry = 8'h01;
            {3'd0, 5'd1, 2'd0}: entry = 8'h55;
            {3'd0, 5'd1, 2'd1}: entry = 8'h11;
            {3'd0, 5'd2, 2'd0}: entry = 8'h77;
            {3'd0, 5'd2, 2'd1}: entry = 8'h54;
            {3'd0, 5'd2, 2'd2}: entry = 8'h21;
            {3'd0, 5'd3, 2'd0}: entry = 8'h87;
            {3'd0, 5'd3, 2'd1}: entry = 8'h76;
            {3'd0, 5'd3, 2'd2}: entry = 8'h65;
            {3'd0, 5'd3, 2'd3}: entry = 8'h43;
            {3'd0, 5'd4, 2'd0}: entry = 8'h97;
            {3'd0, 5'd4, 2'd1}: entry = 8'h86;
            {3'd0, 5'd4, 2'd2}: entry = 8'h75;
            {3'd0, 5'd4, 2'd3}: entry = 8'h53;
            {3'd0, 5'd5, 2'd0}: entry = 8'ha7;
            {3'd0, 5'd5, 2'd1}: entry = 8'h96;
            {3'd0, 5'd5, 2'd2}: entry = 8'h85;
            {3'd0, 5'd5, 2'd3}: entry = 8'h64;
            {3'd0, 5'd6, 2'd0}: entry = 8'hcf;
            {3'd0, 5'd6, 2'd1}: entry = 8'ha6;
            {3'd0, 5'd6, 2'd2}: entry = 8'h95;
            {3'd0, 5'd6, 2'd3}: entry = 8'h74;
            {3'd0, 5'd7, 2'd0}: entry = 8'hcb;
            {3'd0, 5'd7, 2'd1}: entry = 8'hce;
            {3'd0, 5'd7, 2'd2}: entry = 8'ha5;
            {3'd0, 5'd7, 2'd3}: entry = 8'h84;
            {3'd0, 5'd8, 2'd0}: entry = 8'hc8;
            {3'd0, 5'd8, 2'd1}: entry = 8'hca;
            {3'd0, 5'd8, 2'd2}: entry = 8'hcd;
            {3'd0, 5'd8, 2'd3}: entry = 8'h94;
            {3'd0, 5'd9, 2'd0}: entry = 8'hdf;
            {3'd0, 5'd9, 2'd1}: entry = 8'hde;
            {3'd0, 5'd9, 2'd2}: entry = 8'hc9;
            {3'd0, 5'd9, 2'd3}: entry = 8'ha4;
            {3'd0, 5'd10, 2'd0}: entry = 8'hdb;
            {3'd0, 5'd10, 2'd1}: entry = 8'hda;
            {3'd0, 5'd10, 2'd2}: entry = 8'hdd;
            {3'd0, 5'd10, 2'd3}: entry = 8'hcc;
            {3'd0, 5'd11, 2'd0}: entry = 8'hef;
            {3'd0, 5'd11, 2'd1}: entry = 8'hee;
            {3'd0, 5'd11, 2'd2}: entry = 8'hd9;
            {3'd0, 5'd11, 2'd3}: entry = 8'hdc;
            {3'd0, 5'd12, 2'd0}: entry = 8'heb;
            {3'd0, 5'd12, 2'd1}: entry = 8'hea;
            {3'd0, 5'd12, 2'd2}: entry = 8'hed;
            {3'd0, 5'd12, 2'd3}: entry = 8'hd8;
            {3'd0, 5'd13, 2'd0}: entry = 8'hff;
            {3'd0, 5'd13, 2'd1}: entry = 8'he1;
            {3'd0, 5'd13, 2'd2}: entry = 8'he9;
            {3'd0, 5'd13, 2'd3}: entry = 8'hec;
            {3'd0, 5'd14, 2'd0}: entry = 8'hfb;
            {3'd0, 5'd14, 2'd1}: entry = 8'hfe;
            {3'd0, 5'd14, 2'd2}: entry = 8'hfd;
            {3'd0, 5'd14, 2'd3}: entry = 8'he8;
            {3'd0, 5'd15, 2'd0}: entry = 8'hf7;
            {3'd0, 5'd15, 2'd1}: entry = 8'hfa;
            {3'd0, 5'd15, 2'd2}: entry = 8'hf9;
            {3'd0, 5'd15, 2'd3}: entry = 8'hfc;
            {3'd0, 5'd16, 2'd0}: entry = 8'hf4;
            {3'd0, 5'd16, 2'd1}: entry = 8'hf6;
            {3'd0, 5'd16, 2'd2}: entry = 8'hf5;
            {3'd0, 5'd16, 2'd3}: entry = 8'hf8;
            // nC = 2..3
            {3'd1, 5'd0, 2'd0}: entry = 8'h13;
            {3'd1, 5'd1, 2'd0}: entry = 8'h5b;
            {3'd1, 5'd1, 2'd1}: entry = 8'h12;
            {3'd1, 5'd2, 2'd0}: entry = 8'h57;
            {3'd1, 5'd2, 2'd1}: entry = 8'h47;
            {3'd1, 5'd2, 2'd2}: entry = 8'h23;
            {3'd1, 5'd3, 2'd0}: entry = 8'h67;
            {3'd1, 5'd3, 2'd1}: entry = 8'h5a;
            {3'd1, 5'd3, 2'd2}: entry = 8'h59;
            {3'd1, 5'd3, 2'd3}: entry = 8'h35;
            {3'd1, 5'd4, 2'd0}: entry = 8'h77;
            {3'd1, 5'd4, 2'd1}: entry = 8'h56;
            {3'd1, 5'd4, 2'd2}: entry = 8'h55;
            {3'd1, 5'd4, 2'd3}: entry = 8'h34;
            {3'd1, 5'd5, 2'd0}: entry = 8'h74;
            {3'd1, 5'd5, 2'd1}: entry = 8'h66;
            {3'd1, 5'd5, 2'd2}: entry = 8'h65;
            {3'd1, 5'd5, 2'd3}: entry = 8'h46;
            {3'd1, 5'd6, 2'd0}: entry = 8'h87;
            {3'd1, 5'd6, 2'd1}: entry = 8'h76;
            {3'd1, 5'd6, 2'd2}: entry = 8'h75;
            {3'd1, 5'd6, 2'd3}: entry = 8'h58;
            {3'd1, 5'd7, 2'd0}: entry = 8'haf;
            {3'd1, 5'd7, 2'd1}: entry = 8'h86;
            {3'd1, 5'd7, 2'd2}: entry = 8'h85;
            {3'd1, 5'd7, 2'd3}: entry = 8'h54;
            {3'd1, 5'd8, 2'd0}: entry = 8'hab;
            {3'd1, 5'd8, 2'd1}: entry = 8'hae;
            {3'd1, 5'd8, 2'd2}: entry = 8'had;
            {3'd1, 5'd8, 2'd3}: entry = 8'h64;
            {3'd1, 5'd9, 2'd0}: entry = 8'hbf;
            {3'd1, 5'd9, 2'd1}: entry = 8'haa;
            {3'd1, 5'd9, 2'd2}: entry = 8'ha9;
            {3'd1, 5'd9, 2'd3}: entry = 8'h84;
            {3'd1, 5'd10, 2'd0}: entry = 8'hbb;
            {3'd1, 5'd10, 2'd1}: entry = 8'hbe;
            {3'd1, 5'd10, 2'd2}: entry = 8'hbd;
            {3'd1, 5'd10, 2'd3}: entry = 8'hac;
            {3'd1, 5'd11, 2'd0}: entry = 8'hb8;
            {3'd1, 5'd11, 2'd1}: entry = 8'hba;
            {3'd1, 5'd11, 2'd2}: entry = 8'hb9;
            {3'd1, 5'd11, 2'd3}: entry = 8'ha8;
            {3'd1, 5'd12, 2'd0}: entry = 8'hcf;
            {3'd1, 5'd12, 2'd1}: entry = 8'hce;
            {3'd1, 5'd12, 2'd2}: entry = 8'hcd;
            {3'd1, 5'd12, 2'd3}: entry = 8'hbc;
            {3'd1, 5'd13, 2'd0}: entry = 8'hcb;
            {3'd1, 5'd13, 2'd1}: entry = 8'hca;
            {3'd1, 5'd13, 2'd2}: entry = 8'hc9;
            {3'd1, 5'd13, 2'd3}: entry = 8'hcc;
            {3'd1, 5'd14, 2'd0}: entry = 8'hc7;
            {3'd1, 5'd14, 2'd1}: entry = 8'hdb;
            {3'd1, 5'd14, 2'd2}: entry = 8'hc6;
            {3'd1, 5'd14, 2'd3}: entry = 8'hc8;
            {3'd1, 5'd15, 2'd0}: entry = 8'hd9;
            {3'd1, 5'd15, 2'd1}: entry = 8'hd8;
            {3'd1, 5'd15, 2'd2}: entry = 8'hda;
            {3'd1, 5'd15, 2'd3}: entry = 8'hc1;
            {3'd1, 5'd16, 2'd0}: entry = 8'hd7;
            {3'd1, 5'd16, 2'd1}: entry = 8'hd6;
            {3'd1, 5'd16, 2'd2}: entry = 8'hd5;
            {3'd1, 5'd16, 2'd3}: entry = 8'hd4;
            // nC = 4..7
            {3'd2, 5'd0, 2'd0}: entry = 8'h3f;
            {3'd2, 5'd1, 2'd0}: entry = 8'h5f;
            {3'd2, 5'd1, 2'd1}: entry = 8'h3e;
            {3'd2, 5'd2, 2'd0}: entry = 8'h5b;
            {3'd2, 5'd2, 2'd1}: entry = 8'h4f;
            {3'd2, 5'd2, 2'd2}: entry = 8'h3d;
            {3'd2, 5'd3, 2'd0}: entry = 8'h58;
            {3'd2, 5'd3, 2'd1}: entry = 8'h4c;
            {3'd2, 5'd3, 2'd2}: entry = 8'h4e;
            {3'd2, 5'd3, 2'd3}: entry = 8'h3c;
            {3'd2, 5'd4, 2'd0}: entry = 8'h6f;
            {3'd2, 5'd4, 2'd1}: entry = 8'h4a;
            {3'd2, 5'd4, 2'd2}: entry = 8'h4b;
            {3'd2, 5'd4, 2'd3}: entry = 8'h3b;
            {3'd2, 5'd5, 2'd0}: entry = 8'h6b;
            {3'd2, 5'd5, 2'd1}: entry = 8'h48;
            {3'd2, 5'd5, 2'd2}: entry = 8'h49;
            {3'd2, 5'd5, 2'd3}: entry = 8'h3a;
            {3'd2, 5'd6, 2'd0}: entry = 8'h69;
            {3'd2, 5'd6, 2'd1}: entry = 8'h5e;
            {3'd2, 5'd6, 2'd2}: entry = 8'h5d;
            {3'd2, 5'd6, 2'd3}: entry = 8'h39;
            {3'd2, 5'd7, 2'd0}: entry = 8'h68;
            {3'd2, 5'd7, 2'd1}: entry = 8'h5a;
            {3'd2, 5'd7, 2'd2}: entry = 8'h59;
            {3'd2, 5'd7, 2'd3}: entry = 8'h38;
            {3'd2, 5'd8, 2'd0}: entry = 8'h7f;
            {3'd2, 5'd8, 2'd1}: entry = 8'h6e;
            {3'd2, 5'd8, 2'd2}: entry = 8'h6d;
            {3'd2, 5'd8, 2'd3}: entry = 8'h4d;
            {3'd2, 5'd9, 2'd0}: entry = 8'h7b;
            {3'd2, 5'd9, 2'd1}: entry = 8'h7e;
            {3'd2, 5'd9, 2'd2}: entry = 8'h6a;
            {3'd2, 5'd9, 2'd3}: entry = 8'h5c;
            {3'd2, 5'd10, 2'd0}: entry = 8'h8f;
            {3'd2, 5'd10, 2'd1}: entry = 8'h7a;
            {3'd2, 5'd10, 2'd2}: entry = 8'h7d;
            {3'd2, 5'd10, 2'd3}: entry = 8'h6c;
            {3'd2, 5'd11, 2'd0}: entry = 8'h8b;
            {3'd2, 5'd11, 2'd1}: entry = 8'h8e;
            {3'd2, 5'd11, 2'd2}: entry = 8'h79;
            {3'd2, 5'd11, 2'd3}: entry = 8'h7c;
            {3'd2, 5'd12, 2'd0}: entry = 8'h88;
            {3'd2, 5'd12, 2'd1}: entry = 8'h8a;
            {3'd2, 5'd12, 2'd2}: entry = 8'h8d;
            {3'd2, 5'd12, 2'd3}: entry = 8'h78;
            {3'd2, 5'd13, 2'd0}: entry = 8'h9d;
            {3'd2, 5'd13, 2'd1}: entry = 8'h87;
            {3'd2, 5'd13, 2'd2}: entry = 8'h89;
            {3'd2, 5'd13, 2'd3}: entry = 8'h8c;
            {3'd2, 5'd14, 2'd0}: entry = 8'h99;
            {3'd2, 5'd14, 2'd1}: entry = 8'h9c;
            {3'd2, 5'd14, 2'd2}: entry = 8'h9b;
            {3'd2, 5'd14, 2'd3}: entry = 8'h9a;
            {3'd2, 5'd15, 2'd0}: entry = 8'h95;
            {3'd2, 5'd15, 2'd1}: entry = 8'h98;
            {3'd2, 5'd15, 2'd2}: entry = 8'h97;
            {3'd2, 5'd15, 2'd3}: entry = 8'h96;
            {3'd2, 5'd16, 2'd0}: entry = 8'h91;
            {3'd2, 5'd16, 2'd1}: entry = 8'h94;
            {3'd2, 5'd16, 2'd2}: entry = 8'h93;
            {3'd2, 5'd16, 2'd3}: entry = 8'h92;
            // Chroma DC (4:2:0).
            {3'd4, 5'd0, 2'd0}: entry = 8'h11;
            {3'd4, 5'd1, 2'd0}: entry = 8'h57;
            {3'd4, 5'd1, 2'd1}: entry = 8'h01;
            {3'd4, 5'd2, 2'd0}: entry = 8'h54;
            {3'd4, 5'd2, 2'd1}: entry = 8'h56;
            {3'd4, 5'd2, 2'd2}: entry = 8'h21;
            {3'd4, 5'd3, 2'd0}: entry = 8'h53;
            {3'd4, 5'd3, 2'd1}: entry = 8'h63;
            {3'd4, 5'd3, 2'd2}: entry = 8'h62;
            {3'd4, 5'd3, 2'd3}: entry = 8'h55;
            {3'd4, 5'd4, 2'd0}: entry = 8'h52;
            {3'd4, 5'd4, 2'd1}: entry = 8'h73;
            {3'd4, 5'd4, 2'd2}: entry = 8'h72;
            {3'd4, 5'd4, 2'd3}: entry = 8'h60;
            default: ;
        endcase
    end

    always_comb begin
        entry_valid = 1'b0;
        if (nc_sel <= 3'd3) begin
            entry_valid = (total_coeff <= 5'd16) &&
                          ({3'd0, trailing_ones} <= total_coeff);
        end else if (nc_sel == 3'd4) begin
            entry_valid = (total_coeff <= 5'd4) &&
                          ({3'd0, trailing_ones} <= total_coeff);
        end

        n_bits = 5'd0;
        code   = 16'd0;
        if (entry_valid && (nc_sel == 3'd3)) begin
            // The empty block has its own six-bit code.
            n_bits = 5'd6;
            if (total_coeff == 5'd0)
                code = 16'd3;
            else
                code = {9'd0, (total_coeff - 5'd1), trailing_ones};
        end else if (entry_valid) begin
            n_bits = {1'b0, entry[7:4]} + 5'd1;
            code   = {12'd0, entry[3:0]};
        end
    end
endmodule

`default_nettype wire
