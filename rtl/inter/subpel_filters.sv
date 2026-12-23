// Copyright 2026 Mark Gajevskis
// SPDX-License-Identifier: Apache-2.0

// Build the whole and half-sample luma planes for refinement (H.264, clause 8.4.2.2.1).
// Supply 22 rows in order, four consecutive beats per row, with phases 0..3.
// Byte i of phase p is column 4*p+i of the input region, for i = 0..9. The other bytes of a beat
// are not used. Five lanes per phase let adjacent
// groups share an endpoint. In the last phase, G and h use lane 0 for plane column 17.
//
// A six-tap filter runs across each row and down each column. A second vertical filter uses
// the full horizontal sums to produce the diagonal half samples. Only the outputs are clipped.
// Each write carries five bytes, lane 0 in the low byte, with the input phase in *_half.
// There is no backpressure. For input row u at clock a the write schedule is
//   G at a+1 and b at a+4 for u = 2..19, output row u-2
//   h at a+4 and j at a+7 for u = 5..21, output row u-5.
// The row limits allow five earlier rows to fill the vertical histories before use.

`default_nettype none

module subpel_filters #(
    localparam int PW = 2,
    localparam int N = 5
) (
    input  wire           clk,
    input  wire           rst,
    // Region stream from the rotator, 88 clocks per macroblock.
    input  wire           rg_valid,
    input  wire [PW-1:0]  rg_phase,
    input  wire  [4:0]    rg_row,
    input  wire  [175:0]  rg_bytes,
    // G carries whole samples from the centre of the input region.
    output logic          g_we,
    output logic [4:0]    g_row,
    output logic [PW-1:0]  g_half,
    output logic [8*N-1:0]  g_data,
    // b and h carry horizontal and vertical half samples respectively.
    output logic          b_we,
    output logic [4:0]    b_row,
    output logic [PW-1:0]  b_half,
    output logic [8*N-1:0]  b_data,
    output logic          h_we,
    output logic [4:0]    h_row,
    output logic [PW-1:0]  h_half,
    output logic [8*N-1:0]  h_data,
    // j carries samples halfway along both axes.
    output logic          j_we,
    output logic [4:0]    j_row,
    output logic [PW-1:0]  j_half,
    output logic [8*N-1:0]  j_data
);
    localparam int PH = 1 << PW;

    (* keep = "true" *) logic rst_q;
    always_ff @(posedge clk) rst_q <= rst;

    // Each normalised result fits ten signed bits before saturation.
    function automatic logic [7:0] clip8(input logic signed [9:0] s);
        if (s < 10'sd0)        clip8 = 8'd0;
        else if (s > 10'sd255) clip8 = 8'd255;
        else                   clip8 = s[7:0];
    endfunction

    // ---- Input rows and taps ----
    // Each horizontal lane takes six consecutive bytes from this beat.
    logic [7:0] in_b [22];
    always_comb
        for (int i = 0; i < 22; i++) in_b[i] = rg_bytes[8*i +: 8];

    // In the last phase column 12 is already available from phase 2. Use byte 7 for column 17.
    logic [7:0] in_v [N];
    always_comb begin
        for (int k = 0; k < N; k++) in_v[k] = in_b[k + 2];
        if (rg_phase == '1) in_v[0] = in_b[7];
    end

    // Every fourth entry belongs to the current phase, one tap per preceding row.
    (* shreg_extract = "no" *) logic [7:0] ib_q [5*PH][N];
    always_ff @(posedge clk) begin
        if (rg_valid) begin
            for (int k = 0; k < N; k++) ib_q[0][k] <= in_v[k];
            for (int m = 1; m < 5*PH; m++) ib_q[m] <= ib_q[m - 1];
        end
    end

    // Taps a..f have weights 1, -5, 20, 20, -5, 1. Kind 0 spans bytes k..k+5.
    // Kind 1 spans rows u-5..u in the same column.
    logic [7:0] tap [2][N][6];
    always_comb begin
        for (int k = 0; k < N; k++) begin
            for (int m = 0; m < 6; m++) tap[0][k][m] = in_b[k + m];
            tap[1][k][0] = ib_q[5*PH-1][k];
            tap[1][k][1] = ib_q[4*PH-1][k];
            tap[1][k][2] = ib_q[3*PH-1][k];
            tap[1][k][3] = ib_q[2*PH-1][k];
            tap[1][k][4] = ib_q[1*PH-1][k];
            tap[1][k][5] = in_v[k];
        end
    end

    // ---- Row and phase alignment ----
    // Delay the write coordinates alongside each three-clock filter.
    logic       v_q   [1:6];
    logic [4:0] row_q [1:6];
    logic [PW-1:0] ph_q  [1:6];
    always_ff @(posedge clk) begin
        if (rst_q) begin
            for (int s = 1; s <= 6; s++) begin
                v_q[s]   <= 1'b0;
                row_q[s] <= 5'd0;
                ph_q[s]  <= '0;
            end
        end else begin
            v_q[1]   <= rg_valid;
            row_q[1] <= rg_row;
            ph_q[1]  <= rg_phase;
            for (int s = 2; s <= 6; s++) begin
                v_q[s]   <= v_q[s - 1];
                row_q[s] <= row_q[s - 1];
                ph_q[s]  <= ph_q[s - 1];
            end
        end
    end

    // The biased horizontal and vertical sums arrive at a+3, the centre sums at a+6.
    logic signed [14:0] fs [2][N];
    logic signed [19:0] cs [N];

    // Keep five rows of horizontal sums, including the low bits needed by the centre filter.
    (* shreg_extract = "no" *) logic signed [14:0] pb_q [5*PH][N];
    always_ff @(posedge clk) begin
        if (v_q[3]) begin
            for (int k = 0; k < N; k++) pb_q[0][k] <= fs[0][k];
            for (int m = 1; m < 5*PH; m++) pb_q[m] <= pb_q[m - 1];
        end
    end

`ifndef SYNTHESIS
    // Check the range of all six centre taps once the history contains five rows.
    function automatic logic centre_in_range(input logic signed [14:0] sample);
        centre_in_range = sample >= -15'sd2534 && sample <= 15'sd10726;
    endfunction
    always_ff @(posedge clk)
        if (!rst && !rst_q && v_q[3] && row_q[3] >= 5'd5)
            for (int k = 0; k < N; k++) begin
                if (!centre_in_range(fs[0][k]))
                    $fatal(1, "subpel_filters: lane %0d current centre tap %0d out of range", k, fs[0][k]);
                for (int m = 1; m <= 5; m++)
                    if (!centre_in_range(pb_q[m*PH-1][k]))
                        $fatal(1, "subpel_filters: lane %0d centre tap delayed %0d rows out of range (%0d)",
                               k, m, pb_q[m*PH-1][k]);
            end
`endif

    // ---- Horizontal and vertical filters ----
    // For pair sums A=a+f, B=b+e and C=c+d, compute A+1 + 5*(4*C-B+3).
    // This splits the rounding bias 16 between two stages. The low two bits of 3-B are
    // the complement of B[1:0], so only the upper ten bits need a subtract.
    for (genvar x = 0; x < 2; x++) begin : g_kind
        for (genvar k = 0; k < N; k++) begin : g_lane
            (* use_dsp = "no" *) logic [8:0] af, be, cd, af_q;
            (* use_dsp = "no" *) logic signed [11:0] t;
            (* use_dsp = "no" *) logic signed [14:0] sum;
            always_ff @(posedge clk) begin
                af <= {1'b0, tap[x][k][0]} + {1'b0, tap[x][k][5]} + 9'd1;
                be <= {1'b0, tap[x][k][1]} + {1'b0, tap[x][k][4]};
                cd <= {1'b0, tap[x][k][2]} + {1'b0, tap[x][k][3]};
                af_q <= af;
                t <= {{1'b0, cd} - {3'b0, be[8:2]}, ~be[1:0]};
                sum <= (15'(t) <<< 2) + 15'(t) + $signed({6'b0, af_q});
            end
            assign fs[x][k] = sum;
        end
    end

    // ---- Centre filter ----
    // The six weights sum to 32, so the horizontal bias already supplies 32*16 = 512.
    // Taps in -2534..10726 give a sum in -213688..475832, which fits 20 signed bits.
    for (genvar k = 0; k < N; k++) begin : g_centre
        (* use_dsp = "no" *) logic signed [15:0] af, be, cd, af_q;
        (* use_dsp = "no" *) logic signed [17:0] t;
        (* use_dsp = "no" *) logic signed [19:0] sum;
        always_ff @(posedge clk) begin
            af <= pb_q[5*PH-1][k] + fs[0][k];
            be <= pb_q[4*PH-1][k] + pb_q[1*PH-1][k];
            cd <= pb_q[3*PH-1][k] + pb_q[2*PH-1][k];
            af_q <= af;
            t <= (18'(cd) <<< 2) - 18'(be);
            sum <= (20'(t) <<< 2) + 20'(t) + 20'(af_q);
        end
        assign cs[k] = sum;
    end

    // ---- Plane writes ----
    // G comes from the first history register. Divide the other results by 32 or 1024 before clipping.
    always_comb begin
        for (int k = 0; k < N; k++) begin
            g_data[8*k +: 8]     = ib_q[0][k];
        end
    end

    always_ff @(posedge clk) begin
        if (rst_q) begin
            g_we <= 1'b0;  g_row <= 5'd0;  g_half <= '0;

            b_we <= 1'b0;  b_row <= 5'd0;  b_half <= '0;  b_data <= '0;
            h_we <= 1'b0;  h_row <= 5'd0;  h_half <= '0;  h_data <= '0;

            j_we <= 1'b0;  j_row <= 5'd0;  j_half <= '0;  j_data <= '0;
        end else begin
            g_we   <= rg_valid && rg_row >= 5'd2 && rg_row <= 5'd19;
            g_row  <= rg_row - 5'd2;
            g_half <= rg_phase;
            b_we   <= v_q[3] && row_q[3] >= 5'd2 && row_q[3] <= 5'd19;
            b_row  <= row_q[3] - 5'd2;
            b_half <= ph_q[3];
            h_we   <= v_q[3] && row_q[3] >= 5'd5;
            h_row  <= row_q[3] - 5'd5;
            h_half <= ph_q[3];
            for (int k = 0; k < N; k++) begin
                b_data[8*k +: 8] <= clip8(fs[0][k][14:5]);
                h_data[8*k +: 8] <= clip8(fs[1][k][14:5]);
                j_data[8*k +: 8] <= clip8(cs[k][19:10]);
            end
            j_we   <= v_q[6] && row_q[6] >= 5'd5;
            j_row  <= row_q[6] - 5'd5;
            j_half <= ph_q[6];
        end
    end
endmodule

`default_nettype wire
