// Copyright 2026 Mark Gajevskis
// SPDX-License-Identifier: Apache-2.0

// Encode one residual block at a time as H.264 CAVLC codewords.
// Collect levels in scan order, saving only non-zero levels and their preceding zero runs.
// Emit coeff_token and the trailing signs together, then one word per remaining level in
// reverse order, then at most one word containing total_zeros and all coded runs.
//
// Transfer block parameters on start && start_ready. From the next clock supply n_coeff levels,
// including zeros. If the previous block is clear, the token is valid three clocks after the
// last level transfer. A second bank can collect the next block while the output waits.
// The output holds each word until accepted and can send one level per clock.

`default_nettype none

module cavlc_block_gen #(
    localparam int LEVEL_W   = 16,
    localparam int MAX_COEFF = 16
) (
    input  wire                      clk,
    input  wire                      rst,

    // Select 4 chroma DC, 15 AC or 16 full-block positions and the neighbour context.
    input  wire                      start,
    output wire                      start_ready,
    input  wire [4:0]                n_coeff,
    input  wire [2:0]                nc_sel,
    input  wire                      is_chroma_dc,

    // Hold level and zero-based scan position until level_ready. A level must fit the escape code
    // with its 12-bit suffix. The levels of the encoder do at a QP of 10 or more. Only simulation
    // checks it.
    input  wire                      level_valid,
    output logic                     level_ready,
    input  wire [3:0]                level_pos,
    input  wire signed [LEVEL_W-1:0] level,

    // Consume the low cw_length bits, most significant bit first.
    output logic                     cw_valid,
    input  wire                      cw_ready,
    output logic [5:0]               cw_length,
    output logic [31:0]              cw_value,

    // Pulses one clock after the last word transfers.
    output logic                     done
);

    typedef enum logic [2:0] {
        S_IDLE,
        S_PREP,
        S_TOKEN,
        S_LEVEL,
        S_ZERO,
        S_DONE
    } state_t;

    typedef enum logic [2:0] {
        Z_IDLE,
        Z_TOTAL,
        Z_RUN,
        Z_DONE
    } zero_state_t;

    state_t      state_q;
    zero_state_t zero_state_q;

    logic [4:0] n_coeff_q;
    logic [2:0] nc_sel_q;
    logic       is_chroma_dc_q;

    // ---- Block storage ----
    // Each bank holds entries 0 through total_coeff - 1. Collection fills this range before
    // emission starts, so the memories need no reset. One completed block can wait for output.
    (* ram_style = "distributed" *) logic signed [LEVEL_W-1:0] nz_level_q [0:2*MAX_COEFF-1];
    (* ram_style = "distributed" *) logic        [3:0]          nz_run_q   [0:2*MAX_COEFF-1];

    logic collect_active_q, pending_q;
    logic collect_bank_q, pending_bank_q, emit_bank_q;
    logic [4:0] collect_count_q, collect_n_coeff_q, collect_tc_q;
    logic [2:0] collect_nc_sel_q;
    logic collect_chroma_q;
    logic [3:0] collect_last_nz_q;
    logic [1:0] collect_t1_q;
    logic [2:0] collect_signs_q;
    wire emit_active = (state_q != S_IDLE) && (state_q != S_DONE);
    assign start_ready = !collect_active_q && !pending_q &&
                         (!emit_active || (collect_bank_q != emit_bank_q));
    wire adopt = pending_q && !emit_active;
    wire collect_write_bank = collect_bank_q;
    logic [4:0] tc_q;
    logic [3:0] last_nz_pos_q;
    logic [1:0] trailing_ones_q;
    logic [2:0] trailing_signs_q;
    logic [3:0] total_zeros_q;

    // Prepare the next level while the output register holds its predecessor.
    logic                     pre_valid_q;
    logic [4:0]               pre_idx_q;
    logic [LEVEL_W-1:0]       pre_base_q;
    logic [LEVEL_W-1:0]       pre_abs_q;
    logic                     pre_sign_q;
    logic [2:0]               pre_suffix_q;

    logic                     cw_valid_q;
    logic [5:0]               cw_length_q;
    logic [31:0]              cw_value_q;

    logic [4:0] zero_run_idx_q;
    logic [3:0] zeros_left_q;
    logic [5:0] zero_length_q;
    logic [31:0] zero_value_q;
    logic [3:0] rb_run_q;
    logic [4:0] rb_n_q;
    logic [15:0] rb_code_q;

    wire accept_start = start && start_ready;
    wire level_fire = level_valid && level_ready;
    wire cw_fire = cw_valid_q && cw_ready;

    assign level_ready = collect_active_q;
    assign done = (state_q == S_DONE);
    assign cw_valid  = cw_valid_q;
    assign cw_length = cw_length_q;
    assign cw_value  = cw_value_q;

    // ---- Syntax tables ----
    // Chroma DC has a separate token context and a four-position total_zeros table.

    logic [2:0] ct_nc_sel;
    logic [4:0] ct_n;
    logic [15:0] ct_code;
    always_comb ct_nc_sel = is_chroma_dc_q ? 3'd4 : nc_sel_q;

    coeff_token_lut u_coeff_token (
        .nc_sel        (ct_nc_sel),
        .total_coeff   (tc_q),
        .trailing_ones (trailing_ones_q),
        .n_bits        (ct_n),
        .code          (ct_code)
    );

    logic [4:0] tz_n;
    logic [15:0] tz_code;
    total_zeros_lut u_total_zeros (
        .is_chroma_dc(is_chroma_dc_q),
        .total_coeff (tc_q),
        .total_zeros (total_zeros_q),
        .n_bits      (tz_n),
        .code        (tz_code)
    );

    logic [4:0] rb_lookup_idx;
    logic [3:0] rb_lookup_zeros;
    logic [3:0] rb_lookup_run;
    logic [4:0] rb_n;
    logic [15:0] rb_code;
    // Look up the next run using the zero count that remains after the current run.
    always_comb begin
        rb_lookup_idx   = 5'd0;
        rb_lookup_zeros = 4'd0;
        if (zero_state_q == Z_TOTAL) begin
            rb_lookup_idx   = tc_q - 5'd1;
            rb_lookup_zeros = total_zeros_q;
        end else if (zero_state_q == Z_RUN) begin
            rb_lookup_idx   = zero_run_idx_q - 5'd1;
            rb_lookup_zeros = zeros_left_q - rb_run_q;
        end
        rb_lookup_run = nz_run_q[int'(emit_bank_q)*MAX_COEFF + int'(rb_lookup_idx[3:0])];
    end
    run_before_lut u_run_before (
        .zeros_left(rb_lookup_zeros),
        .run       (rb_lookup_run),
        .n_bits    (rb_n),
        .code      (rb_code)
    );

    // ---- Level preparation ----
    // Skip the unit levels whose signs travel with the token. Use each remaining magnitude
    // to choose the suffix length for the following level.
    logic                     pre_load;
    logic [4:0]               pre_load_idx;
    logic [2:0]               pre_load_suffix;
    logic                     pre_load_first;
    logic signed [LEVEL_W-1:0] pre_load_level;
    logic [LEVEL_W-1:0]       pre_load_source;
    logic [LEVEL_W-1:0]       pre_load_base;
    logic [LEVEL_W-1:0]       pre_load_abs;
    logic                     pre_load_sign;
    logic                     pre_load_adjust;
    logic [2:0]               suffix_after_pre;

    always_comb begin
        suffix_after_pre = pre_suffix_q;
        if (suffix_after_pre == 3'd0)
            suffix_after_pre = 3'd1;
        if ((pre_abs_q >
             (LEVEL_W'(3) <<< (suffix_after_pre - 3'd1))) &&
            (suffix_after_pre < 3'd6))
            suffix_after_pre = suffix_after_pre + 3'd1;
    end

    always_comb begin
        pre_load        = 1'b0;
        pre_load_idx    = 5'd0;
        pre_load_suffix = 3'd0;
        pre_load_first  = 1'b0;

        if ((state_q == S_PREP) &&
            (tc_q > {3'd0, trailing_ones_q})) begin
            pre_load        = 1'b1;
            pre_load_idx    = tc_q - 5'd1 - {3'd0, trailing_ones_q};
            pre_load_suffix = ((tc_q > 5'd10) &&
                               (trailing_ones_q < 2'd3)) ? 3'd1 : 3'd0;
            pre_load_first  = 1'b1;
        end else if ((state_q == S_TOKEN) || (state_q == S_LEVEL)) begin
            // Advance only when the output register can take the prepared word.
            pre_load        = cw_fire && pre_valid_q &&
                              (pre_idx_q != 5'd0);
            pre_load_idx    = pre_idx_q - 5'd1;
            pre_load_suffix = suffix_after_pre;
            pre_load_first  = 1'b0;
        end
    end

    // The upper bits encode magnitude minus one. Subtract one more for the first level
    // when fewer than three trailing ones exclude a further unit level.
    always_comb begin
        pre_load_level  = nz_level_q[int'(emit_bank_q)*MAX_COEFF + int'(pre_load_idx[3:0])];
        pre_load_sign   = pre_load_level[LEVEL_W-1];
        pre_load_source = pre_load_sign
                        ? ~LEVEL_W'(pre_load_level)
                        :  LEVEL_W'(pre_load_level);
        pre_load_adjust = pre_load_first && (trailing_ones_q < 2'd3);
        if (pre_load_sign)
            pre_load_base = pre_load_source - LEVEL_W'(pre_load_adjust);
        else
            pre_load_base = pre_load_source - LEVEL_W'(1) -
                            LEVEL_W'(pre_load_adjust);
        pre_load_abs = pre_load_source + LEVEL_W'(pre_load_sign);
    end

    // ---- Prefix and suffix ----
    // The sign is the low bit of levelCode. With suffix length zero, prefix 14 takes
    // four extra bits. Prefix 15 requires the escape value to fit in twelve bits.
    logic [4:0]  pre_level_n;
    logic [27:0] pre_level_code;
    always_comb begin
        logic [LEVEL_W:0] level_code_now;
        logic [LEVEL_W-1:0] half_threshold;
        logic [LEVEL_W-1:0] reduced_upper;
        logic [4:0] prefix_value;
        logic [5:0] suffix_value;
        logic [11:0] escape_suffix;

        level_code_now = {pre_base_q, pre_sign_q};
        half_threshold = '0;
        reduced_upper  = '0;
        prefix_value   = 5'd0;
        suffix_value   = 6'd0;
        escape_suffix  = 12'd0;
        pre_level_n    = 5'd0;
        pre_level_code = 28'd0;

        if (pre_suffix_q == 3'd0) begin
            if (pre_base_q < LEVEL_W'(7)) begin
                pre_level_n    = 5'(level_code_now) + 5'd1;
                pre_level_code = 28'd1;
            end else if (pre_base_q < LEVEL_W'(15)) begin
                reduced_upper  = pre_base_q - LEVEL_W'(7);
                pre_level_n    = 5'd19;
                pre_level_code = 28'h0000010 |
                                 28'({reduced_upper[2:0], pre_sign_q});
            end else begin
                reduced_upper  = pre_base_q - LEVEL_W'(15);
                escape_suffix  = {reduced_upper[10:0], pre_sign_q};
                pre_level_n    = 5'd28;
                pre_level_code = 28'h0001000 | 28'(escape_suffix);
            end
        end else begin
            half_threshold = LEVEL_W'(15) <<< (pre_suffix_q - 3'd1);
            if (pre_base_q < half_threshold) begin
                prefix_value = 5'(level_code_now >> pre_suffix_q);
                suffix_value = 6'(level_code_now &
                    ((17'(1) << pre_suffix_q) - 17'(1)));
                pre_level_n = 5'd1 + prefix_value +
                              {2'd0, pre_suffix_q};
                pre_level_code = (28'(1) << pre_suffix_q) |
                                 28'(suffix_value);
            end else begin
                reduced_upper  = pre_base_q - half_threshold;
                escape_suffix  = {reduced_upper[10:0], pre_sign_q};
                pre_level_n    = 5'd28;
                pre_level_code = 28'h0001000 | 28'(escape_suffix);
            end
        end
    end

    // ---- Block collection ----
    // Keep signs for at most the last three unit levels, newest first. Zeros do not break
    // the sequence. A larger magnitude starts the count over.
    always_ff @(posedge clk) begin
        if (rst) begin
            collect_active_q <= 1'b0;
            pending_q <= 1'b0;
            collect_bank_q <= 1'b0;
            pending_bank_q <= 1'b0;
            collect_count_q <= 5'd0;
            collect_n_coeff_q <= 5'd0;
            collect_nc_sel_q <= 3'd0;
            collect_chroma_q <= 1'b0;
            collect_tc_q <= 5'd0;
            collect_last_nz_q <= 4'd0;
            collect_t1_q <= 2'd0;
            collect_signs_q <= 3'd0;
        end else begin
            if (adopt)
                pending_q <= 1'b0;
            if (accept_start) begin
                collect_active_q <= 1'b1;
                collect_count_q <= 5'd0;
                collect_n_coeff_q <= n_coeff;
                collect_nc_sel_q <= nc_sel;
                collect_chroma_q <= is_chroma_dc;
                collect_tc_q <= 5'd0;
                collect_last_nz_q <= 4'd0;
                collect_t1_q <= 2'd0;
                collect_signs_q <= 3'd0;
            end
            if (level_fire) begin
                collect_count_q <= collect_count_q + 5'd1;
                if (level != '0) begin
                    collect_last_nz_q <= level_pos;
                    collect_tc_q <= collect_tc_q + 5'd1;

                    if ((level == LEVEL_W'(1)) ||
                        (level == -LEVEL_W'(1))) begin
                        unique case (collect_t1_q)
                            2'd0: collect_signs_q <=
                                {2'd0, level[LEVEL_W-1]};
                            2'd1: collect_signs_q <=
                                {1'b0, level[LEVEL_W-1], collect_signs_q[0]};
                            2'd2: collect_signs_q <=
                                {level[LEVEL_W-1], collect_signs_q[1:0]};
                            default: collect_signs_q <=
                                {level[LEVEL_W-1], collect_signs_q[2:1]};
                        endcase
                        if (collect_t1_q != 2'd3)
                            collect_t1_q <= collect_t1_q + 2'd1;
                    end else begin
                        collect_t1_q  <= 2'd0;
                        collect_signs_q <= 3'd0;
                    end
                end

                if (collect_count_q == collect_n_coeff_q - 5'd1) begin
                    collect_active_q <= 1'b0;
                    pending_q <= 1'b1;
                    pending_bank_q <= collect_bank_q;
                    collect_bank_q <= ~collect_bank_q;
                end
            end
        end
    end

    // The distance from the previous non-zero position gives the run after subtracting one.
    always_ff @(posedge clk) begin
        if (!rst && level_fire && (level != '0)) begin
            nz_level_q[int'(collect_write_bank)*MAX_COEFF + int'(collect_tc_q[3:0])] <= level;
            if (collect_tc_q == 5'd0)
                nz_run_q[int'(collect_write_bank)*MAX_COEFF + int'(collect_tc_q[3:0])] <= level_pos;
            else
                nz_run_q[int'(collect_write_bank)*MAX_COEFF + int'(collect_tc_q[3:0])] <=
                    level_pos - collect_last_nz_q - 4'd1;
        end
    end

`ifndef SYNTHESIS
    // Check the block length, the separation of the banks and the range of the escape code.
    wire [LEVEL_W-1:0] escape_base = (pre_suffix_q == 3'd0) ? LEVEL_W'(15)
                                                            : LEVEL_W'(15) << (pre_suffix_q - 3'd1);
    always_ff @(posedge clk) begin
        if (!rst && accept_start && ((is_chroma_dc ? n_coeff == 5'd4 : n_coeff inside {5'd15, 5'd16}) !== 1'b1))
            $fatal(1, "cavlc_block_gen: block of %0d coefficients, chroma DC %0d", n_coeff, is_chroma_dc);
        if (!rst && level_fire && emit_active &&
            (collect_write_bank == emit_bank_q))
            $fatal(1, "cavlc_block_gen: input and output use the same bank");
        if (!rst && pre_valid_q && ({1'b0, pre_base_q} >= {1'b0, escape_base} + (LEVEL_W + 1)'(2048)))
            $fatal(1, "cavlc_block_gen: level too large for the escape code");
    end
`endif

    // ---- Word sequence ----
    // Take the completed bank and its counts together. The token can leave before the
    // zero counts and runs finish packing.
    always_ff @(posedge clk) begin
        if (rst) begin
            state_q           <= S_IDLE;
            zero_state_q      <= Z_IDLE;
            n_coeff_q         <= 5'd0;
            nc_sel_q          <= 3'd0;
            is_chroma_dc_q    <= 1'b0;
            tc_q              <= 5'd0;
            last_nz_pos_q     <= 4'd0;
            trailing_ones_q   <= 2'd0;
            trailing_signs_q  <= 3'd0;
            total_zeros_q     <= 4'd0;
            pre_valid_q       <= 1'b0;
            pre_idx_q         <= 5'd0;
            pre_base_q        <= '0;
            pre_abs_q         <= '0;
            pre_sign_q        <= 1'b0;
            pre_suffix_q      <= 3'd0;
            cw_valid_q        <= 1'b0;
            cw_length_q       <= 6'd0;
            cw_value_q        <= 32'd0;
            zero_run_idx_q    <= 5'd0;
            zeros_left_q      <= 4'd0;
            zero_length_q     <= 6'd0;
            zero_value_q      <= 32'd0;
            rb_run_q          <= 4'd0;
            rb_n_q            <= 5'd0;
            rb_code_q         <= 16'd0;
            emit_bank_q <= 1'b0;
        end else if (adopt) begin
            emit_bank_q      <= pending_bank_q;
            state_q          <= S_PREP;
            zero_state_q     <= Z_IDLE;
            n_coeff_q        <= collect_n_coeff_q;
            nc_sel_q         <= collect_nc_sel_q;
            is_chroma_dc_q   <= collect_chroma_q;
            tc_q             <= collect_tc_q;
            last_nz_pos_q    <= collect_last_nz_q;
            trailing_ones_q  <= collect_t1_q;
            trailing_signs_q <= collect_signs_q;
            total_zeros_q    <= 4'd0;
            pre_valid_q      <= 1'b0;
            pre_idx_q        <= 5'd0;
            cw_valid_q       <= 1'b0;
            cw_length_q      <= 6'd0;
            cw_value_q       <= 32'd0;
            zero_run_idx_q   <= 5'd0;
            zeros_left_q     <= 4'd0;
            zero_length_q    <= 6'd0;
            zero_value_q     <= 32'd0;
            rb_run_q         <= 4'd0;
            rb_n_q           <= 5'd0;
            rb_code_q        <= 16'd0;
        end else begin
            case (state_q)
                S_IDLE: ;

                S_PREP: begin
                    logic [3:0] total_zeros_now;
                    total_zeros_now = 4'd0;
                    if ((tc_q != 5'd0) && (tc_q < n_coeff_q))
                        total_zeros_now =
                            4'(({1'b0, last_nz_pos_q} + 5'd1) - tc_q);
                    total_zeros_q <= total_zeros_now;
                    pre_valid_q <= (tc_q > {3'd0, trailing_ones_q});

                    cw_valid_q  <= 1'b1;
                    cw_length_q <= {1'b0, ct_n} +
                                   {4'd0, trailing_ones_q};
                    cw_value_q  <= (32'(ct_code) << trailing_ones_q) |
                                   32'(trailing_signs_q);
                    state_q <= S_TOKEN;

                    zero_length_q <= 6'd0;
                    zero_value_q  <= 32'd0;
                    zeros_left_q  <= total_zeros_now;
                    if ((tc_q != 5'd0) && (tc_q < n_coeff_q))
                        zero_state_q <= Z_TOTAL;
                    else
                        zero_state_q <= Z_DONE;
                end

                S_TOKEN: begin
                    if (cw_fire) begin
                        if (pre_valid_q) begin
                            cw_valid_q  <= 1'b1;
                            cw_length_q <= {1'b0, pre_level_n};
                            cw_value_q  <= 32'(pre_level_code);
                            pre_valid_q <= (pre_idx_q != 5'd0);
                            state_q <= S_LEVEL;
                        end else if (tc_q == 5'd0) begin
                            cw_valid_q <= 1'b0;
                            state_q <= S_DONE;
                        end else begin
                            cw_valid_q <= 1'b0;
                            state_q <= S_ZERO;
                        end
                    end
                end

                S_LEVEL: begin
                    if (cw_fire) begin
                        if (pre_valid_q) begin
                            cw_valid_q  <= 1'b1;
                            cw_length_q <= {1'b0, pre_level_n};
                            cw_value_q  <= 32'(pre_level_code);
                            pre_valid_q <= (pre_idx_q != 5'd0);
                        end else begin
                            if (tc_q == n_coeff_q) begin
                                cw_valid_q <= 1'b0;
                                state_q <= S_DONE;
                            end else if (zero_state_q == Z_DONE) begin
                                // The packed runs can follow the last level without a gap.
                                cw_valid_q  <= 1'b1;
                                cw_length_q <= zero_length_q;
                                cw_value_q  <= zero_value_q;
                                state_q <= S_ZERO;
                            end else begin
                                cw_valid_q <= 1'b0;
                                state_q <= S_ZERO;
                            end
                        end
                    end
                end

                S_ZERO: begin
                    if (cw_fire) begin
                        cw_valid_q <= 1'b0;
                        state_q <= S_DONE;
                    end else if (!cw_valid_q &&
                                 (zero_state_q == Z_DONE)) begin
                        cw_valid_q  <= 1'b1;
                        cw_length_q <= zero_length_q;
                        cw_value_q  <= zero_value_q;
                    end
                end

                S_DONE: begin
                    cw_valid_q <= 1'b0;
                    state_q <= S_IDLE;
                end
                default: begin
                    cw_valid_q <= 1'b0;
                    state_q <= S_IDLE;
                end
            endcase

            if (pre_load) begin
                pre_idx_q    <= pre_load_idx;
                pre_base_q   <= pre_load_base;
                pre_abs_q    <= pre_load_abs;
                pre_sign_q   <= pre_load_sign;
                pre_suffix_q <= pre_load_suffix;
            end

            // ---- Zero runs ----
            // Pack runs in parallel with the levels. Once all zeros are accounted for, stop.
            // Any zeros before the first non-zero level are implicit.
            if (state_q != S_PREP) begin
                case (zero_state_q)
                    Z_IDLE: ;
                    Z_TOTAL: begin
                        zero_length_q <= {1'b0, tz_n};
                        zero_value_q  <= 32'(tz_code);
                        zeros_left_q  <= total_zeros_q;
                        if ((tc_q < 5'd2) || (total_zeros_q == 4'd0)) begin
                            zero_state_q <= Z_DONE;
                        end else begin
                            zero_run_idx_q <= tc_q - 5'd1;
                            rb_run_q        <= rb_lookup_run;
                            rb_n_q          <= rb_n;
                            rb_code_q       <= rb_code;
                            zero_state_q   <= Z_RUN;
                        end
                    end
                    Z_RUN: begin
                        zero_length_q <= zero_length_q + {1'b0, rb_n_q};
                        zero_value_q  <= (zero_value_q << rb_n_q) |
                                         32'(rb_code_q);
                        zeros_left_q <= zeros_left_q - rb_run_q;
                        if ((zero_run_idx_q == 5'd1) ||
                            ((zeros_left_q - rb_run_q) == 4'd0)) begin
                            zero_state_q <= Z_DONE;
                        end else begin
                            zero_run_idx_q <= zero_run_idx_q - 5'd1;
                            rb_run_q        <= rb_lookup_run;
                            rb_n_q          <= rb_n;
                            rb_code_q       <= rb_code;
                        end
                    end
                    Z_DONE: ;
                    default: zero_state_q <= Z_IDLE;
                endcase
            end
        end
    end
endmodule

`default_nettype wire
