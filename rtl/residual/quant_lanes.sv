// Copyright 2026 Mark Gajevskis
// SPDX-License-Identifier: Apache-2.0

// Four lanes share their multipliers between quantisation and inverse scaling.
// Each lane registers its operands, multiplies, adds a rounding offset and selects the output bits.
// Present data, classes and operation together on beat_valid. One beat can enter every clock.
// out_valid marks the result four clocks later. Neither end can stall.
//
// Forward scaling works on magnitudes and restores the sign after shifting. Separate DC blocks
// use class 0, twice the selected offset and one more bit of right shift.
// For inverse DC, supply class 0 and the inverse Hadamard results. Both planes shift right by two.
// Luma rounds by adding two first. Chroma uses QPc + 6 to double the scale factor.

module quant_lanes
    import quant_tables_pkg::*;
(
    input  logic        clk,
    input  logic        rst,

    // qp_set selects qp for this clock and all subsequent beats until the next qp_set.
    input  logic        qp_set,
    input  logic [5:0]  qp,

    // The operation applies to all lanes. cls selects a position class (0..2) per lane.
    input  logic        beat_valid,
    input  logic        op_iquant,  // 0 quantise, 1 inverse scale
    input  logic        dc_mode,  // Forward scaling for a separate DC block.
    input  logic        intra_rounding,  // Select intra (1) or inter (0) offset.
    input  logic [1:0]  dc_iq,  // Inverse scaling for 0 regular, 1 luma DC, 2 chroma DC.
    input  logic [1:0]  cls   [4],
    input  logic signed [17:0] din  [4],

    // Four signed levels or scaled coefficients.
    output logic        out_valid,
    output logic signed [17:0] dout [4]
);

    // ---- QP selection ----
    // Bypass the register when the first beat arrives with its QP.
    logic [5:0] qp_reg;
    always_ff @(posedge clk) begin
        if (rst)
            qp_reg <= '0;
        else if (qp_set)
            qp_reg <= qp;
    end
    wire [5:0] eff_qp = qp_set ? qp : qp_reg;

    function automatic logic [17:0] abs18(input logic signed [17:0] v);
        logic signed [18:0] ext, negext;
        begin
            ext    = {v[17], v};
            negext = -ext;
            abs18  = v[17] ? negext[17:0] : {1'b0, v[16:0]};
        end
    endfunction

    // ---- Operand registers ----
    // The magnitude of -2^17 needs 19 bits as a positive signed operand. Both scale tables
    // fit a positive signed 18-bit operand, so each lane needs just one 19x18 multiplier.
    logic        s0_valid, s0_iquant;
    logic        s0_dcw, s1_dcw, s2_dcw;  // Inverse DC takes bits 19..2.
    logic [4:0]  s0_qbits;    // QBITS_PLUS_L, +1 when dc_mode
    logic [22:0] s0_f;        // forward offset, 2 for luma DC inverse, else 0
    logic        s0_sign [4];
    logic signed [18:0] s0_a [4];   // DSP A input register
    logic signed [17:0] s0_b [4];   // DSP B input register

    always_ff @(posedge clk) begin
        if (rst) begin
            s0_valid <= 1'b0;
        end else begin
            s0_valid  <= beat_valid;
            s0_iquant <= op_iquant;
            s0_qbits  <= QBITS_PLUS_L[eff_qp] + {4'b0, dc_mode};
            s0_dcw    <= op_iquant && (dc_iq != 2'd0);
            if (op_iquant) begin
                s0_f <= (dc_iq == 2'd1) ? 23'd2 : 23'd0;
            end else if (intra_rounding) begin
                s0_f <= dc_mode ? {F_INTRA_SHIFTED[eff_qp], 1'b0}
                                : {1'b0, F_INTRA_SHIFTED[eff_qp]};
            end else begin
                s0_f <= dc_mode ? {F_INTER_SHIFTED[eff_qp], 1'b0}
                                : {1'b0, F_INTER_SHIFTED[eff_qp]};
            end
            for (int i = 0; i < 4; i++) begin
                s0_sign[i] <= din[i][17];
                s0_a[i]    <= op_iquant ? {din[i][17], din[i]}
                                        : $signed({1'b0, abs18(din[i])});
                s0_b[i]    <= op_iquant
                    ? $signed({5'b0, V_SHIFTED[eff_qp][cls[i]]})
                    : $signed(MF_SHIFTED[eff_qp][dc_mode ? 2'd0 : cls[i]]);
            end
        end
    end

    // ---- Product ----
    // The inverse multiplier includes the power of two from the QP.
    logic        s1_valid, s1_iquant;
    logic [4:0]  s1_qbits;
    logic [22:0] s1_f;
    logic        s1_sign [4];
    logic signed [36:0] s1_mul [4];

    always_ff @(posedge clk) begin
        if (rst) begin
            s1_valid <= 1'b0;
        end else begin
            s1_valid  <= s0_valid;
            s1_iquant <= s0_iquant;
            s1_qbits  <= s0_qbits;
            s1_f      <= s0_f;
            s1_dcw    <= s0_dcw;
            for (int i = 0; i < 4; i++) begin
                s1_sign[i] <= s0_sign[i];
                s1_mul[i]  <= s0_a[i] * s0_b[i];
            end
        end
    end

    // ---- Rounding ----
    // The offset travels with the beat so consecutive operations can use different rounding.
    logic        s2_valid, s2_iquant;
    logic [4:0]  s2_qbits;
    logic        s2_sign [4];
    logic signed [36:0] s2_acc [4];

    always_ff @(posedge clk) begin
        if (rst) begin
            s2_valid <= 1'b0;
        end else begin
            s2_valid  <= s1_valid;
            s2_iquant <= s1_iquant;
            s2_qbits  <= s1_qbits;
            s2_dcw    <= s1_dcw;
            for (int i = 0; i < 4; i++) begin
                s2_sign[i] <= s1_sign[i];
                s2_acc[i]  <= s1_mul[i] + $signed({14'b0, s1_f});
            end
        end
    end

    // ---- Output selection ----
    // Only the forward path needs a variable shift. Inverse scaling selects a fixed bit range.
    always_ff @(posedge clk) begin
        if (rst) begin
            out_valid <= 1'b0;
        end else begin
            out_valid <= s2_valid;
            for (int i = 0; i < 4; i++) begin
                logic [36:0]        shifted;
                logic [17:0]        quant_mag;
                logic signed [18:0] quant_wide;
                logic signed [17:0] quant_signed;
                shifted      = $unsigned(s2_acc[i]) >> s2_qbits;
                quant_mag    = shifted[17:0];
                quant_wide   = s2_sign[i] ? -$signed({1'b0, quant_mag})
                                          : $signed({1'b0, quant_mag});
                quant_signed = quant_wide[17:0];
                if (!s2_iquant)
                    dout[i] <= quant_signed;
                else if (s2_dcw)
                    dout[i] <= s2_acc[i][19:2];
                else
                    dout[i] <= s2_acc[i][17:0];
`ifndef SYNTHESIS
                // Check that the signed inverse result fits in 18 bits.
                if (s2_valid && s2_iquant) begin
                    if (s2_dcw) begin
                        if (s2_acc[i][36:20] !== {17{s2_acc[i][19]}})
                            $fatal(1, "quant_lanes: inverse DC overflow in lane %0d, sum %0d", i, s2_acc[i]);
                    end else begin
                        if (s2_acc[i][36:18] !== {19{s2_acc[i][17]}})
                            $fatal(1, "quant_lanes: inverse AC overflow in lane %0d, sum %0d", i, s2_acc[i]);
                    end
                end
`endif
            end
        end
    end
endmodule
