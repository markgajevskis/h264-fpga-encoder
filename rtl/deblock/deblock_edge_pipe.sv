// Copyright 2026 Mark Gajevskis
// SPDX-License-Identifier: Apache-2.0

// Filter one line of eight reconstructed samples across a luma or chroma block edge.
// Four stages compute differences, test thresholds, clip corrections and apply them.
// A fifth register selects the filtered or unchanged samples and returns the tag.
// Present all inputs together on in_valid. A beat at c gives out_valid at c+5.
// Neither side can stall. Wait for updated samples before issuing an edge that uses them.

`default_nettype none

module deblock_edge_pipe #(
    parameter int TAG_W = 8
) (
    input  wire                     clk,
    input  wire                     rst,
    // The tag identifies the line. Boundary strength bS ranges from 0 (off) to 4 (strong).
    input  wire                     in_valid,
    input  wire [TAG_W-1:0]         in_tag,
    input  wire                     is_chroma,
    input  wire [3:0]               bS,
    // alpha limits the edge jump, beta the side variations and tc0 the base correction.
    input  wire [7:0]               alpha,
    input  wire [4:0]               beta,
    input  wire [4:0]               tc0,
    // In increasing index order the samples are p3, p2, p1, p0 | q0, q1, q2, q3.
    input  wire [3:0][7:0]          p,
    input  wire [3:0][7:0]          q,
    // Results keep the input order. The outermost samples always pass through.
    output logic                    out_valid,
    output logic [TAG_W-1:0]        out_tag,
    output logic [3:0][7:0]         p_out,
    output logic [3:0][7:0]         q_out
);

    function automatic logic [7:0] absdiff8(
        input logic [7:0] a,
        input logic [7:0] b
    );
        absdiff8 = (a > b) ? (a - b) : (b - a);
    endfunction

    function automatic logic signed [11:0] clip_delta(
        input logic signed [11:0] value,
        input logic [5:0] limit
    );
        logic signed [11:0] hi;
        logic signed [11:0] lo;
        begin
            hi = $signed({6'd0, limit});
            lo = -hi;
            if (value < lo)
                clip_delta = lo;
            else if (value > hi)
                clip_delta = hi;
            else
                clip_delta = value;
        end
    endfunction

    function automatic logic [7:0] clip_sample(
        input logic signed [11:0] value
    );
        begin
            if (value < 12'sd0)
                clip_sample = 8'd0;
            else if (value > 12'sd255)
                clip_sample = 8'd255;
            else
                clip_sample = value[7:0];
        end
    endfunction

    // ---- Pipeline registers ----
    // Carry both sides and the tag with the filter decisions so any sample can pass through.
    logic s0_valid;
    logic [TAG_W-1:0] s0_tag;
    logic s0_chroma;
    logic [3:0] s0_bs;
    logic [7:0] s0_alpha;
    logic [7:0] s0_beta;
    logic [4:0] s0_tc0;
    logic [3:0][7:0] s0_p, s0_q;
    logic [7:0] s0_d_p0q0, s0_d_p1p0, s0_d_q1q0;
    logic [7:0] s0_d_p2p0, s0_d_q2q0;

    logic s1_valid;
    logic [TAG_W-1:0] s1_tag;
    logic s1_chroma;
    logic [3:0] s1_bs;
    logic [4:0] s1_tc0;
    logic [3:0][7:0] s1_p, s1_q;
    logic s1_filter, s1_ap, s1_aq, s1_close;
    logic [5:0] s1_tc;
    logic signed [11:0] s1_delta_pre;
    logic signed [11:0] s1_p1_pre, s1_q1_pre;
    logic [7:0] s1_p0_strong3, s1_p1_strong3;
    logic [7:0] s1_q0_strong3, s1_q1_strong3;
    logic [10:0] s1_p2_strong_a, s1_p2_strong_b;
    logic [10:0] s1_q2_strong_a, s1_q2_strong_b;
    logic [7:0] s1_p0_strong1, s1_q0_strong1;

    logic s2_valid;
    logic [TAG_W-1:0] s2_tag;
    logic s2_chroma;
    logic [3:0] s2_bs;
    logic [3:0][7:0] s2_p, s2_q;
    logic s2_filter, s2_ap, s2_aq, s2_close;
    logic signed [11:0] s2_delta, s2_p1_delta, s2_q1_delta;
    logic [7:0] s2_p0_strong3, s2_p1_strong3, s2_p2_strong3;
    logic [7:0] s2_q0_strong3, s2_q1_strong3, s2_q2_strong3;
    logic [7:0] s2_p0_strong1, s2_q0_strong1;

    logic s3_valid;
    logic [TAG_W-1:0] s3_tag;
    logic s3_chroma;
    logic [3:0] s3_bs;
    logic [3:0][7:0] s3_p, s3_q;
    logic s3_filter, s3_ap, s3_aq, s3_close;
    logic signed [11:0] s3_p0_sum, s3_q0_sum;
    logic signed [11:0] s3_p1_sum, s3_q1_sum;
    logic [7:0] s3_p0_strong3, s3_p1_strong3, s3_p2_strong3;
    logic [7:0] s3_q0_strong3, s3_q1_strong3, s3_q2_strong3;
    logic [7:0] s3_p0_strong1, s3_q0_strong1;

    always_ff @(posedge clk) begin
        if (rst) begin
            s0_valid <= 1'b0;
            s1_valid <= 1'b0;
            s2_valid <= 1'b0;
            s3_valid <= 1'b0;
            out_valid <= 1'b0;
            out_tag <= '0;
            p_out <= '0;
            q_out <= '0;
        end else begin
            // ---- Sample differences ----
            s0_valid <= in_valid;
            s0_tag <= in_tag;
            s0_chroma <= is_chroma;
            s0_bs <= bS;
            s0_alpha <= alpha;
            s0_beta <= {3'd0, beta};
            s0_tc0 <= tc0;
            s0_p <= p;
            s0_q <= q;
            s0_d_p0q0 <= absdiff8(p[3], q[0]);
            s0_d_p1p0 <= absdiff8(p[2], p[3]);
            s0_d_q1q0 <= absdiff8(q[1], q[0]);
            s0_d_p2p0 <= absdiff8(p[1], p[3]);
            s0_d_q2q0 <= absdiff8(q[2], q[0]);

            // ---- Filter decisions and candidate values ----
            // Test the edge and its two sides independently. Smooth luma sides each increase
            // the central correction limit by one. Chroma always increases it by one.
            s1_valid <= s0_valid;
            s1_tag <= s0_tag;
            s1_chroma <= s0_chroma;
            s1_bs <= s0_bs;
            s1_tc0 <= s0_tc0;
            s1_p <= s0_p;
            s1_q <= s0_q;
            s1_filter <= (s0_bs != 4'd0)
                      && (s0_d_p0q0 < s0_alpha)
                      && (s0_d_p1p0 < s0_beta)
                      && (s0_d_q1q0 < s0_beta);
            s1_ap <= (s0_d_p2p0 < s0_beta);
            s1_aq <= (s0_d_q2q0 < s0_beta);
            s1_close <= s0_d_p0q0 < ((s0_alpha >> 2) + 8'd2);
            s1_tc <= {1'b0, s0_tc0}
                   + (s0_chroma ? 6'd1
                                : (6'(s0_d_p2p0 < s0_beta)
                                   + 6'(s0_d_q2q0 < s0_beta)));
            s1_delta_pre <=
                (($signed({4'd0, s0_q[0]})
                  - $signed({4'd0, s0_p[3]})) <<< 2)
                + ($signed({4'd0, s0_p[2]})
                   - $signed({4'd0, s0_q[1]})) + 12'sd4;
            s1_p1_pre <= $signed({4'd0, s0_p[1]})
                       + (($signed({4'd0, s0_p[3]})
                           + $signed({4'd0, s0_q[0]}) + 12'sd1) >>> 1)
                       - ($signed({4'd0, s0_p[2]}) <<< 1);
            s1_q1_pre <= $signed({4'd0, s0_q[2]})
                       + (($signed({4'd0, s0_p[3]})
                           + $signed({4'd0, s0_q[0]}) + 12'sd1) >>> 1)
                       - ($signed({4'd0, s0_q[1]}) <<< 1);
            s1_p0_strong3 <= 8'(
                (12'(s0_p[1]) + (12'(s0_p[2]) << 1)
                 + (12'(s0_p[3]) << 1) + (12'(s0_q[0]) << 1)
                 + 12'(s0_q[1]) + 12'd4) >> 3);
            s1_p1_strong3 <= 8'(
                (12'(s0_p[1]) + 12'(s0_p[2]) + 12'(s0_p[3])
                 + 12'(s0_q[0]) + 12'd2) >> 2);
            // Split the weighted sums for p2 and q2 across two clocks to shorten the adder path.
            s1_p2_strong_a <= (11'(s0_p[0]) << 1)
                            + (11'(s0_p[1]) << 1) + 11'd4;
            s1_p2_strong_b <= 11'(s0_p[1]) + 11'(s0_p[2])
                            + 11'(s0_p[3]) + 11'(s0_q[0]);
            s1_p0_strong1 <= 8'(
                ((12'(s0_p[2]) << 1) + 12'(s0_p[3])
                 + 12'(s0_q[1]) + 12'd2) >> 2);
            s1_q0_strong3 <= 8'(
                (12'(s0_p[2]) + (12'(s0_p[3]) << 1)
                 + (12'(s0_q[0]) << 1) + (12'(s0_q[1]) << 1)
                 + 12'(s0_q[2]) + 12'd4) >> 3);
            s1_q1_strong3 <= 8'(
                (12'(s0_p[3]) + 12'(s0_q[0]) + 12'(s0_q[1])
                 + 12'(s0_q[2]) + 12'd2) >> 2);
            s1_q2_strong_a <= (11'(s0_q[3]) << 1)
                            + (11'(s0_q[2]) << 1) + 11'd4;
            s1_q2_strong_b <= 11'(s0_q[2]) + 11'(s0_q[1])
                            + 11'(s0_q[0]) + 11'(s0_p[3]);
            s1_q0_strong1 <= 8'(
                ((12'(s0_q[1]) << 1) + 12'(s0_q[0])
                 + 12'(s0_p[2]) + 12'd2) >> 2);

            // ---- Correction limits ----
            // Only the two central samples use the increased limit.
            s2_valid <= s1_valid;
            s2_tag <= s1_tag;
            s2_chroma <= s1_chroma;
            s2_bs <= s1_bs;
            s2_p <= s1_p;
            s2_q <= s1_q;
            s2_filter <= s1_filter;
            s2_ap <= s1_ap;
            s2_aq <= s1_aq;
            s2_close <= s1_close;
            s2_delta <= clip_delta(s1_delta_pre >>> 3, s1_tc);
            s2_p1_delta <= clip_delta(
                s1_p1_pre >>> 1, {1'b0, s1_tc0});
            s2_q1_delta <= clip_delta(
                s1_q1_pre >>> 1, {1'b0, s1_tc0});
            s2_p0_strong3 <= s1_p0_strong3;
            s2_p1_strong3 <= s1_p1_strong3;
            s2_p2_strong3 <= 8'(
                (12'(s1_p2_strong_a) + 12'(s1_p2_strong_b)) >> 3);
            s2_q0_strong3 <= s1_q0_strong3;
            s2_q1_strong3 <= s1_q1_strong3;
            s2_q2_strong3 <= 8'(
                (12'(s1_q2_strong_a) + 12'(s1_q2_strong_b)) >> 3);
            s2_p0_strong1 <= s1_p0_strong1;
            s2_q0_strong1 <= s1_q0_strong1;

            // ---- Normal filtering ----
            // Apply opposite corrections across the edge and retain signed sums until saturation.
            s3_valid <= s2_valid;
            s3_tag <= s2_tag;
            s3_chroma <= s2_chroma;
            s3_bs <= s2_bs;
            s3_p <= s2_p;
            s3_q <= s2_q;
            s3_filter <= s2_filter;
            s3_ap <= s2_ap;
            s3_aq <= s2_aq;
            s3_close <= s2_close;
            s3_p0_sum <= $signed({4'd0, s2_p[3]}) + s2_delta;
            s3_q0_sum <= $signed({4'd0, s2_q[0]}) - s2_delta;
            s3_p1_sum <= $signed({4'd0, s2_p[2]}) + s2_p1_delta;
            s3_q1_sum <= $signed({4'd0, s2_q[1]}) + s2_q1_delta;
            s3_p0_strong3 <= s2_p0_strong3;
            s3_p1_strong3 <= s2_p1_strong3;
            s3_p2_strong3 <= s2_p2_strong3;
            s3_q0_strong3 <= s2_q0_strong3;
            s3_q1_strong3 <= s2_q1_strong3;
            s3_q2_strong3 <= s2_q2_strong3;
            s3_p0_strong1 <= s2_p0_strong1;
            s3_q0_strong1 <= s2_q0_strong1;

            // ---- Output selection ----
            // For strength 4, each smooth luma side can update three samples if the edge
            // difference is small enough. Chroma updates at most one sample on either side.
            out_valid <= s3_valid;
            out_tag <= s3_tag;
            p_out <= s3_p;
            q_out <= s3_q;
            if (s3_filter) begin
                if (s3_bs == 4'd4) begin
                    if (s3_chroma) begin
                        p_out[3] <= s3_p0_strong1;
                        q_out[0] <= s3_q0_strong1;
                    end else begin
                        if (s3_ap && s3_close) begin
                            p_out[3] <= s3_p0_strong3;
                            p_out[2] <= s3_p1_strong3;
                            p_out[1] <= s3_p2_strong3;
                        end else begin
                            p_out[3] <= s3_p0_strong1;
                        end
                        if (s3_aq && s3_close) begin
                            q_out[0] <= s3_q0_strong3;
                            q_out[1] <= s3_q1_strong3;
                            q_out[2] <= s3_q2_strong3;
                        end else begin
                            q_out[0] <= s3_q0_strong1;
                        end
                    end
                end else begin
                    p_out[3] <= clip_sample(s3_p0_sum);
                    q_out[0] <= clip_sample(s3_q0_sum);
                    if (!s3_chroma && s3_ap)
                        p_out[2] <= clip_sample(s3_p1_sum);
                    if (!s3_chroma && s3_aq)
                        q_out[1] <= clip_sample(s3_q1_sum);
                end
            end
        end
    end
endmodule

`default_nettype wire
