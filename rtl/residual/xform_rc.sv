// Copyright 2026 Mark Gajevskis
// SPDX-License-Identifier: Apache-2.0

// Transform a 4x4 residual or a block of DC coefficients, first across rows and then down columns.
// The row pass fills a 4x4 array. The column pass computes one output row per clock, then a
// registered rounding step applies in_post. Signed intermediate results must fit in 18 bits.
//
// Supply four rows with the same mode. With consecutive inputs at c through c+3, leave c+4
// through c+7 free for the column pass. Results appear at c+6 through c+9. Gaps between input
// rows delay the column pass. A single chroma DC row at c reserves only c+1 and returns at c+3.
// Neither port can stall the column pass. pre_valid announces each output one clock early.
`default_nettype none

module xform_rc #(
    parameter int TAG_W = 8
) (
    input  wire                clk,
    input  wire                rst,
    // Supply the tag and rounding selection on the first valid row.
    input  wire                in_valid,
    input  wire                in_single,  // Four chroma DC values in one row.
    input  wire         [1:0]  in_mode,  // 0/1 forward/inverse core, 2/3 Hadamard.
    input  wire         [1:0]  in_post,  // 0 pass, 1 round /2, 2 round /64.
    input  wire  [TAG_W-1:0]   in_tag,
    input  wire signed  [17:0] in_row [4],
    // Advance notice lets the caller prepare matching data for the output row.
    output logic               pre_valid,
    output logic        [1:0]  pre_idx,
    output logic [TAG_W-1:0]   pre_tag,
    // Results carry the block tag and a zero-based row index.
    output logic               out_valid,
    output logic        [1:0]  out_idx,
    output logic [TAG_W-1:0]   out_tag,
    output logic signed [17:0] out_row [4]
);
    localparam logic [1:0] M_FDCT = 2'd0;
    localparam logic [1:0] M_IDCT = 2'd1;

    logic [1:0] in_cnt_q, emit_cnt_q, mode_q, post_q, v_post_q;
    logic       emit_q, emit_single_q;
    logic       v_valid_q;
    logic [1:0] v_idx_q;
    logic [TAG_W-1:0] tag_q, v_tag_q;
    logic signed [17:0] t_q [4][4];
    logic signed [17:0] v_q [4];

    wire h_inv = (in_mode == M_IDCT);
    wire h_dct = (in_mode == M_FDCT);
    wire v_inv = (mode_q == M_IDCT);
    wire v_dct = (mode_q == M_FDCT);

    assign pre_valid = v_valid_q;
    assign pre_idx   = v_idx_q;
    assign pre_tag   = v_tag_q;

    // ---- Row pass ----
    // The inverse core pairs inputs 0 and 2. Both forward transforms pair 0 and 3.
    function automatic logic [71:0] lvl1(
        input logic inv,
        input logic signed [17:0] x0, input logic signed [17:0] x1,
        input logic signed [17:0] x2, input logic signed [17:0] x3
    );
        logic signed [17:0] p, f0, f1, f2, f3;
        begin
            p  = inv ? x2 : x3;
            f0 = x0 + p;
            f1 = x0 - p;
            f2 = x1 + (inv ? (x3 >>> 1) : x2);
            f3 = (inv ? (x1 >>> 1) : x1) - (inv ? x3 : x2);
            lvl1 = {f3, f2, f1, f0};
        end
    endfunction

    logic signed [17:0] hf0, hf1, hf2, hf3;
    logic signed [17:0] hy [4];
    always_comb begin
        logic signed [17:0] pp, qq, rr, ss;
        {hf3, hf2, hf1, hf0} = lvl1(h_inv, in_row[0], in_row[1], in_row[2], in_row[3]);
        pp = hf0 + hf2;
        qq = hf0 - hf2;
        rr = (h_dct ? (hf1 <<< 1) : hf1) + hf3;
        ss = hf1 - (h_dct ? (hf3 <<< 1) : hf3);
        hy[0] = pp;
        hy[1] = rr;
        hy[2] = h_inv ? ss : qq;
        hy[3] = h_inv ? qq : ss;
    end

    // ---- Column pass ----
    // Each output row needs only one pair of sums or differences per column.
    logic signed [17:0] vy [4];
    always_comb begin
        logic use02, sub;
        use02 = v_inv ? ((emit_cnt_q == 2'd0) || (emit_cnt_q == 2'd3)) : !emit_cnt_q[0];
        sub   = emit_cnt_q[1];
        for (int j = 0; j < 4; j++) begin
            logic signed [17:0] p, q, r, a, b;
            p = v_inv ? t_q[2][j] : t_q[3][j];
            q = (v_inv && !use02) ? (t_q[1][j] >>> 1) : t_q[1][j];
            r = !v_inv ? t_q[2][j] : (use02 ? (t_q[3][j] >>> 1) : t_q[3][j]);
            // Complement and carry in one for subtraction on the same adder.
            a = t_q[0][j] + (p ^ {18{!use02}}) + {17'd0, !use02};
            b = q + (r ^ {18{!use02}}) + {17'd0, !use02};
            if (v_dct && emit_cnt_q == 2'd1) a = a <<< 1;
            if (v_dct && emit_cnt_q == 2'd3) b = b <<< 1;
            vy[j] = a + (b ^ {18{sub}}) + {17'd0, sub};
        end
    end

    function automatic logic signed [17:0] apply_post(input logic [1:0] sel, input logic signed [17:0] x);
        // The highest discarded bit supplies the rounding increment even for negative values.
        logic signed [17:0] shifted;
        logic round_up;
        begin
            unique case (sel)
                2'd1:    begin shifted = x >>> 1; round_up = x[0]; end
                2'd2:    begin shifted = x >>> 6; round_up = x[5]; end
                default: begin shifted = x;       round_up = 1'b0; end
            endcase
            apply_post = shifted + $signed({17'd0, round_up});
        end
    endfunction

    // ---- Block timing ----
    // The last input starts a run of one or four column results without gaps.
    always_ff @(posedge clk) begin
        if (rst) begin
            in_cnt_q   <= 2'd0;
            emit_cnt_q <= 2'd0;
            emit_q     <= 1'b0;
            v_valid_q  <= 1'b0;
            out_valid  <= 1'b0;
        end else begin
            if (emit_q) begin
                emit_cnt_q <= emit_cnt_q + 2'd1;
                if (emit_single_q || (emit_cnt_q == 2'd3))
                    emit_q <= 1'b0;
            end
            if (in_valid) begin
                if (in_single) begin
                    in_cnt_q      <= 2'd0;
                    emit_q        <= 1'b1;
                    emit_single_q <= 1'b1;
                    emit_cnt_q    <= 2'd0;
                end else begin
                    in_cnt_q <= in_cnt_q + 2'd1;
                    if (in_cnt_q == 2'd3) begin
                        emit_q        <= 1'b1;
                        emit_single_q <= 1'b0;
                        emit_cnt_q    <= 2'd0;
                    end
                end
            end
            v_valid_q <= emit_q;
            out_valid <= v_valid_q;
        end
    end

    // Zero padding makes the first column-pass result equal to the single transformed row.
    always_ff @(posedge clk) begin
        if (in_valid) begin
            if (in_cnt_q == 2'd0) begin
                mode_q <= in_mode;
                post_q <= in_post;
                tag_q  <= in_tag;
            end
            for (int j = 0; j < 4; j++)
                t_q[in_cnt_q][j] <= hy[j];
            if (in_single)
                for (int k = 1; k < 4; k++)
                    for (int j = 0; j < 4; j++)
                        t_q[k][j] <= 18'sd0;
        end
        v_idx_q  <= emit_cnt_q;
        v_tag_q  <= tag_q;
        v_post_q <= post_q;
        out_idx  <= v_idx_q;
        out_tag  <= v_tag_q;
        for (int j = 0; j < 4; j++) begin
            v_q[j]     <= vy[j];
            out_row[j] <= apply_post(v_post_q, v_q[j]);
        end
    end

`ifndef SYNTHESIS
    // Check that input never overwrites a block during its column pass.
    always_ff @(posedge clk)
        if (!rst && in_valid && emit_q)
            $fatal(1, "xform_rc: input row while a block is emitted");
`endif
endmodule

`default_nettype wire
