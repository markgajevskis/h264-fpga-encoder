// Copyright 2026 Mark Gajevskis
// SPDX-License-Identifier: Apache-2.0

// mb_field_ser emits the skip run and macroblock header as right-aligned codewords.
//
// A P slice starts each coded macroblock with mb_skip_run, even for a run of zero.
// At the end of a P slice a run can stand alone. Otherwise mb_type selects the fields
// that follow. I16 includes its coded block pattern (CBP) in the type. I4x4 codes 16 modes
// relative to their predictions. P16x16 codes the two components of a motion vector difference.
// Both send a separate CBP. A QP delta follows for I16 or a non-zero CBP.
//
// Pulse start while idle and keep all field inputs stable until the transfer with cw_last.
// The first word appears one clock after start. Each cw_valid && cw_ready transfer makes
// room for the next field in the following clock. A stall holds the word and its flags.
// Wait until the clock after the last transfer to start again.

`default_nettype none

module mb_field_ser #(
    // The caller must bound run_value by MAX_RUN. A run of 65535 needs 33 code bits.
    parameter int RUN_W = 7,
    parameter int MAX_RUN = (RUN_W == 16) ? 65534 : (1 << RUN_W) - 1
) (
    // Synchronous reset and one-clock request.
    input  wire                 clk,
    input  wire                 rst,
    input  wire                 start,

    // Select a run, a macroblock or both. A run precedes the macroblock when both are present.
    input  wire                 run_present,
    input  wire [RUN_W-1:0]     run_value,
    input  wire                 mb_present,
    // Slice and macroblock classes, intra modes and coded block pattern.
    input  wire                 slice_is_p,
    input  wire                 mb_is_inxn,
    input  wire                 mb_is_p16,
    input  wire [1:0]           i16_mode,
    input  wire                 cbp_luma_ac,
    input  wire [3:0]           cbp_luma_4bits,
    input  wire [1:0]           cbp_chroma,
    input  wire [1:0]           chroma_mode,
    // I4x4 modes in the block order of the standard, block zero in the low nibble.
    input  wire [16*4-1:0]      chosen_modes,
    input  wire [16*4-1:0]      pred_modes,
    // Motion vector differences in quarter samples (x up to +/-134, y up to +/-38) and QP delta.
    input  wire signed [8:0]    mvd_x,
    input  wire signed [6:0]    mvd_y,
    input  wire signed [6:0]    mb_qp_delta,

    // cw_length includes leading zeros. cw_mb excludes the skip run from header bit counts.
    output logic                cw_valid,
    input  wire                 cw_ready,
    output logic [5:0]          cw_length,
    output logic [31:0]         cw_value,
    output logic                cw_mb,
    output logic                cw_last
);

    // codeNum + 1 needs an extra bit for a full-width run and ten bits for a signed
    // nine-bit field. The latter reaches 513 at -256.
    localparam int CN_W = (RUN_W + 1 > 10) ? RUN_W + 1 : 10;
    localparam int MSB_W = $clog2(CN_W);

    // Reject a run that exceeds its counter or the 32-bit output at elaboration.
    if (RUN_W < 1 || RUN_W > 16 || MAX_RUN < 0 ||
        MAX_RUN >= (1 << RUN_W) || MAX_RUN > 65534) begin : g_bad_run
        $fatal(1, "mb_field_ser: RUN_W=%0d and MAX_RUN=%0d must fit the run counter and 32-bit codeword",
               RUN_W, MAX_RUN);
        invalid_mb_skip_run_configuration reject();
    end

    typedef enum logic [2:0] {
        F_RUN, F_TYPE, F_MODE, F_CHROMA, F_CBP, F_MVDX, F_MVDY, F_QPD
    } field_t;

    logic       active_q;       // More fields follow the registered word.
    field_t     fld_q;
    logic [3:0] mi_q;           // I4x4 block number for the next mode.
    logic [CN_W-1:0] val_q;

    assign cw_value = 32'(val_q);

    // ---- Field selection ----
    // Select the first field while idle so start only needs to enable the register.
    wire advance = active_q && (!cw_valid || cw_ready);
    wire do_load = start || advance;
    field_t cur_fld;
    always_comb cur_fld = active_q ? fld_q : (run_present ? F_RUN : F_TYPE);

    wire cbp_nz = (|cbp_luma_4bits) || (|cbp_chroma);

    field_t nxt_fld;
    logic   is_last;
    always_comb begin
        nxt_fld = F_QPD;
        is_last = 1'b0;
        unique case (cur_fld)
            F_RUN: begin
                nxt_fld = F_TYPE;
                is_last = !mb_present;
            end
            F_TYPE:   nxt_fld = mb_is_p16 ? F_MVDX : (mb_is_inxn ? F_MODE : F_CHROMA);
            F_MODE:   nxt_fld = (mi_q == 4'd15) ? F_CHROMA : F_MODE;
            F_CHROMA: nxt_fld = mb_is_inxn ? F_CBP : F_QPD;
            F_MVDX:   nxt_fld = F_MVDY;
            F_MVDY:   nxt_fld = F_CBP;
            F_CBP: begin
                nxt_fld = F_QPD;
                is_last = !cbp_nz;
            end
            F_QPD:    is_last = 1'b1;
            default: ;
        endcase
    end

    // ---- Coded block pattern ----
    // Invert the intra and inter columns of H.264 Table 9-4 for 4:2:0. Index by chroma
    // in the upper two bits and the four luma quadrants below. Entries give codeNum + 1.
    function automatic logic [5:0] cbp_intra_cn1(input logic [5:0] cbp);
        case (cbp)
            6'd0: cbp_intra_cn1 = 6'd4;   6'd1: cbp_intra_cn1 = 6'd30;  6'd2: cbp_intra_cn1 = 6'd31;  6'd3: cbp_intra_cn1 = 6'd18;
            6'd4: cbp_intra_cn1 = 6'd32;  6'd5: cbp_intra_cn1 = 6'd19;  6'd6: cbp_intra_cn1 = 6'd38;  6'd7: cbp_intra_cn1 = 6'd9;
            6'd8: cbp_intra_cn1 = 6'd33;  6'd9: cbp_intra_cn1 = 6'd39;  6'd10: cbp_intra_cn1 = 6'd20; 6'd11: cbp_intra_cn1 = 6'd10;
            6'd12: cbp_intra_cn1 = 6'd21; 6'd13: cbp_intra_cn1 = 6'd11; 6'd14: cbp_intra_cn1 = 6'd12; 6'd15: cbp_intra_cn1 = 6'd3;
            6'd16: cbp_intra_cn1 = 6'd17; 6'd17: cbp_intra_cn1 = 6'd34; 6'd18: cbp_intra_cn1 = 6'd35; 6'd19: cbp_intra_cn1 = 6'd22;
            6'd20: cbp_intra_cn1 = 6'd36; 6'd21: cbp_intra_cn1 = 6'd23; 6'd22: cbp_intra_cn1 = 6'd40; 6'd23: cbp_intra_cn1 = 6'd5;
            6'd24: cbp_intra_cn1 = 6'd37; 6'd25: cbp_intra_cn1 = 6'd41; 6'd26: cbp_intra_cn1 = 6'd24; 6'd27: cbp_intra_cn1 = 6'd6;
            6'd28: cbp_intra_cn1 = 6'd25; 6'd29: cbp_intra_cn1 = 6'd7;  6'd30: cbp_intra_cn1 = 6'd8;  6'd31: cbp_intra_cn1 = 6'd2;
            6'd32: cbp_intra_cn1 = 6'd42; 6'd33: cbp_intra_cn1 = 6'd43; 6'd34: cbp_intra_cn1 = 6'd44; 6'd35: cbp_intra_cn1 = 6'd26;
            6'd36: cbp_intra_cn1 = 6'd45; 6'd37: cbp_intra_cn1 = 6'd27; 6'd38: cbp_intra_cn1 = 6'd47; 6'd39: cbp_intra_cn1 = 6'd13;
            6'd40: cbp_intra_cn1 = 6'd46; 6'd41: cbp_intra_cn1 = 6'd48; 6'd42: cbp_intra_cn1 = 6'd28; 6'd43: cbp_intra_cn1 = 6'd14;
            6'd44: cbp_intra_cn1 = 6'd29; 6'd45: cbp_intra_cn1 = 6'd15; 6'd46: cbp_intra_cn1 = 6'd16; 6'd47: cbp_intra_cn1 = 6'd1;
            default: cbp_intra_cn1 = 6'd1;
        endcase
    endfunction

    function automatic logic [5:0] cbp_inter_cn1(input logic [5:0] cbp);
        case (cbp)
            6'd0: cbp_inter_cn1 = 6'd1;   6'd1: cbp_inter_cn1 = 6'd3;   6'd2: cbp_inter_cn1 = 6'd4;   6'd3: cbp_inter_cn1 = 6'd8;
            6'd4: cbp_inter_cn1 = 6'd5;   6'd5: cbp_inter_cn1 = 6'd9;   6'd6: cbp_inter_cn1 = 6'd18;  6'd7: cbp_inter_cn1 = 6'd14;
            6'd8: cbp_inter_cn1 = 6'd6;   6'd9: cbp_inter_cn1 = 6'd19;  6'd10: cbp_inter_cn1 = 6'd10; 6'd11: cbp_inter_cn1 = 6'd15;
            6'd12: cbp_inter_cn1 = 6'd11; 6'd13: cbp_inter_cn1 = 6'd16; 6'd14: cbp_inter_cn1 = 6'd17; 6'd15: cbp_inter_cn1 = 6'd12;
            6'd16: cbp_inter_cn1 = 6'd2;  6'd17: cbp_inter_cn1 = 6'd33; 6'd18: cbp_inter_cn1 = 6'd34; 6'd19: cbp_inter_cn1 = 6'd37;
            6'd20: cbp_inter_cn1 = 6'd35; 6'd21: cbp_inter_cn1 = 6'd38; 6'd22: cbp_inter_cn1 = 6'd45; 6'd23: cbp_inter_cn1 = 6'd41;
            6'd24: cbp_inter_cn1 = 6'd36; 6'd25: cbp_inter_cn1 = 6'd46; 6'd26: cbp_inter_cn1 = 6'd39; 6'd27: cbp_inter_cn1 = 6'd42;
            6'd28: cbp_inter_cn1 = 6'd40; 6'd29: cbp_inter_cn1 = 6'd43; 6'd30: cbp_inter_cn1 = 6'd44; 6'd31: cbp_inter_cn1 = 6'd20;
            6'd32: cbp_inter_cn1 = 6'd7;  6'd33: cbp_inter_cn1 = 6'd25; 6'd34: cbp_inter_cn1 = 6'd26; 6'd35: cbp_inter_cn1 = 6'd21;
            6'd36: cbp_inter_cn1 = 6'd27; 6'd37: cbp_inter_cn1 = 6'd22; 6'd38: cbp_inter_cn1 = 6'd47; 6'd39: cbp_inter_cn1 = 6'd29;
            6'd40: cbp_inter_cn1 = 6'd28; 6'd41: cbp_inter_cn1 = 6'd48; 6'd42: cbp_inter_cn1 = 6'd23; 6'd43: cbp_inter_cn1 = 6'd30;
            6'd44: cbp_inter_cn1 = 6'd24; 6'd45: cbp_inter_cn1 = 6'd31; 6'd46: cbp_inter_cn1 = 6'd32; 6'd47: cbp_inter_cn1 = 6'd13;
            default: cbp_inter_cn1 = 6'd1;
        endcase
    endfunction

    // ---- Macroblock type and prediction ----
    // I16 combines the luma mode and CBP in mb_type. P slices reserve the first five
    // type numbers for inter coding, shifting both intra types by five.
    logic [4:0] i16_type;
    always_comb i16_type = 5'(6'd1 + (slice_is_p ? 6'd5 : 6'd0) + {4'd0, i16_mode}
                              + {2'd0, cbp_chroma, 2'd0} + (cbp_luma_ac ? 6'd12 : 6'd0));

    logic [3:0] chosen_a [0:15];
    logic [3:0] pred_a   [0:15];
    always_comb begin
        for (int k = 0; k < 16; k++) begin
            chosen_a[k] = chosen_modes[4*k +: 4];
            pred_a[k]   = pred_modes[4*k +: 4];
        end
    end
    // A match sends just the bit 1. Otherwise send zero and the three-bit index among
    // the eight remaining modes, skipping the predicted mode in the numbering.
    logic [3:0] cur_c, cur_p;
    logic [2:0] cur_c_dec;
    logic       mode_hit;
    logic [2:0] mode_rem;
    always_comb begin
        cur_c = chosen_a[mi_q];
        cur_p = pred_a[mi_q];
        cur_c_dec = cur_c[2:0] - 3'd1;
        mode_hit = (cur_c == cur_p);
        mode_rem = (cur_c < cur_p) ? cur_c[2:0] : cur_c_dec;
    end

    // ---- Exp-Golomb coding ----
    // Signed fields map to twice the magnitude for positive inputs and one more for
    // non-positive inputs. This gives codeNum + 1 directly.
    logic [8:0] sv, sv_mag;
    logic [9:0] se_cn1;
    always_comb begin
        unique case (cur_fld)
            F_MVDX:  sv = mvd_x;
            F_MVDY:  sv = {{2{mvd_y[6]}}, mvd_y};
            default: sv = {{2{mb_qp_delta[6]}}, mb_qp_delta};
        endcase
        sv_mag = sv[8] ? (~sv + 9'd1) : sv;
        se_cn1 = {sv_mag, (sv[8] || (sv == 9'd0))};
    end

    logic [CN_W-1:0] cn1;
    always_comb begin
        unique case (cur_fld)
            F_RUN:    cn1 = CN_W'(run_value) + CN_W'(1);
            F_TYPE:   cn1 = mb_is_p16 ? CN_W'(1)
                          : (mb_is_inxn ? (slice_is_p ? CN_W'(6) : CN_W'(1))
                                        : CN_W'(6'(i16_type) + 6'd1));
            F_CHROMA: cn1 = CN_W'(chroma_mode) + CN_W'(1);
            F_CBP:    cn1 = CN_W'(mb_is_p16 ? cbp_inter_cn1({cbp_chroma, cbp_luma_4bits})
                                            : cbp_intra_cn1({cbp_chroma, cbp_luma_4bits}));
            default:  cn1 = CN_W'(se_cn1);
        endcase
    end

    // A leading one at bit k needs k prefix zeros. The total length is 2*k + 1.
    logic [MSB_W-1:0] cn1_msb;
    always_comb begin
        cn1_msb = '0;
        for (int b = 1; b < CN_W; b++)
            if (cn1[b]) cn1_msb = MSB_W'(b);
    end

    logic [5:0]      w_len;
    logic [CN_W-1:0] w_val;
    always_comb begin
        if (cur_fld == F_MODE) begin
            w_len = mode_hit ? 6'd1 : 6'd4;
            w_val = mode_hit ? CN_W'(1) : CN_W'({1'b0, mode_rem});
        end else begin
            w_len = 6'({cn1_msb, 1'b1});
            w_val = cn1;
        end
    end

    // ---- Registered output ----
    // active_q clears when the last word is loaded. cw_valid stays high until it transfers.
    always_ff @(posedge clk) begin
        if (rst) begin
            active_q <= 1'b0;
            fld_q <= F_RUN;
            mi_q <= 4'd0;
            cw_valid <= 1'b0;
            cw_last <= 1'b0;
            cw_mb <= 1'b0;
        end else begin
            if (do_load) begin
                cw_valid <= 1'b1;
                cw_last <= is_last;
                cw_mb <= (cur_fld != F_RUN);
                active_q <= !is_last;
                fld_q <= nxt_fld;
                if (cur_fld == F_TYPE)
                    mi_q <= 4'd0;
                else if (cur_fld == F_MODE)
                    mi_q <= mi_q + 4'd1;
            end else if (cw_ready) begin
                cw_valid <= 1'b0;
            end
`ifndef SYNTHESIS
            // Check that each start has work and the previous word has left.
            if (start && (active_q || cw_valid))
                $fatal(1, "mb_field_ser: start while words of the previous macroblock are pending");
            if (start && !run_present && !mb_present)
                $fatal(1, "mb_field_ser: start without a field (run_present and mb_present both 0)");
`endif
        end
    end

    always_ff @(posedge clk) begin
        if (do_load) begin
            cw_length <= w_len;
            val_q <= w_val;
        end
    end
endmodule

`default_nettype wire
