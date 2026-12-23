// Copyright 2026 Mark Gajevskis
// SPDX-License-Identifier: Apache-2.0

// Supply eight luma predictions per refinement step and replay the winning prediction to the store.
// Each beat covers four columns. Group g occupies bytes 4*g through 4*g+3, in order from
// top left to bottom right around the centre, skipping the centre. Each pass has 64 output beats.
//
// During the 88 consecutive filter beats, delay the half samples to meet the diagonal samples.
// An h write for row r+1, phase p gives half-sample beat 4*r+p three clocks later.
// Save all four planes for the quarter-sample search and final prediction.
//
// Pulse pass_start at clock S with pass_final and the offset from the whole-sample winner.
// The quarter pass uses the half-sample winner as centre. Its first four reads supply the row
// above the first output. Reads run from S+1 to S+68, with complemented predictions at S+6..S+69.
// The final pass takes the winning vector directly. Reads run from S+1 to S+64 and predictor
// writes from S+2 to S+65. Neither pass can pause.
// Start no earlier than the last half-sample beat. Wait until after the last read before
// starting another pass or writing the planes.

`default_nettype none

module subpel_planes #(
    localparam int PW = 2,
    localparam int N = 5,
    localparam int LN = 4,
    localparam int OW = 6,
    localparam int HW = 256
) (
    input  wire           clk,
    input  wire           rst,
    // Whole (G), horizontal (b), vertical (h) and diagonal (j) writes, five bytes per phase.
    input  wire           g_we,
    input  wire  [4:0]    g_row,
    input  wire [PW-1:0]  g_half,
    input  wire  [8*N-1:0]  g_data,
    input  wire           b_we,
    input  wire  [4:0]    b_row,
    input  wire [PW-1:0]  b_half,
    input  wire  [8*N-1:0]  b_data,
    input  wire           h_we,
    input  wire  [4:0]    h_row,
    input  wire [PW-1:0]  h_half,
    input  wire  [8*N-1:0]  h_data,
    input  wire           j_we,
    input  wire  [4:0]    j_row,
    input  wire [PW-1:0]  j_half,
    input  wire  [8*N-1:0]  j_data,
    // Offsets in quarter samples must be -2, 0 or 2 for refinement and -3..3 for final prediction.
    input  wire           pass_start,
    input  wire           pass_final,
    input  wire signed [2:0] pass_x,
    input  wire signed [2:0] pass_y,
    // Stage 0 supplies half samples, stage 1 complemented quarter samples. ref_col is the word column.
    output logic          ref_valid,
    output logic          ref_stage,
    output logic [OW-1:0] ref_ord,
    output logic [1:0]    ref_col,
    output logic [HW-1:0] half_rows,
    output logic [64*LN-1:0] quarter_avg,
    // The final word, with an enable bit for its column.
    output logic [3:0]    luma_we,
    output logic [3:0]    luma_row,
    output logic [31:0]   luma_data
);
    (* keep = "true" *) logic rst_q;
    always_ff @(posedge clk) rst_q <= rst;

    // ---- Filter inputs ----
    // Index the planes in the order G, b, h, j.
    wire  [3:0]  x_we = {j_we, h_we, b_we, g_we};
    logic [4:0]  x_row [4];
    logic [1:0]  x_half [4];
    logic [39:0] x_data [4];
    always_comb begin
        x_row[0] = g_row;  x_half[0] = g_half;  x_data[0] = g_data;
        x_row[1] = b_row;  x_half[1] = b_half;  x_data[1] = b_data;
        x_row[2] = h_row;  x_half[2] = h_half;  x_data[2] = h_data;
        x_row[3] = j_row;  x_half[3] = j_half;  x_data[3] = j_data;
    end

    // ---- Pass control ----
    // Read G and b at one row index and h and j at another. The vertical offset selects
    // the initial rows. Each set of four reads advances both indices by one.
    logic       run_q, fin_q;       // Read in progress and final pass selection.
    logic [6:0] cnt_q;              // Counts 0..3 prime the quarter pass. Counts 4..67 cover rows 0..15.
    logic       s1_q, s2_q, t_q;    // Centre column type, reverse traversal, centre row type.
    logic       xodd_q, yodd_q;
    logic [4:0] row_q [2];          // Index 0 for G and b, index 1 for h and j.
    wire  [1:0] grp = cnt_q[1:0] ^ {2{s2_q}};
    wire        first = cnt_q[1:0] == 2'd0;
    wire        out_rd = run_q && cnt_q[6:2] != 5'd0;   // Exclude the four priming reads.

    logic [1:0] half_v_q;           // an h write of row 1 .. 16, one and two clocks ago
    logic       ord_v_q;            // Advance the beat index during refinement and final writes.

    always_ff @(posedge clk) begin
        if (rst_q) begin
            run_q <= 1'b0;
            fin_q <= 1'b0;
            cnt_q <= 7'd0;
            s1_q <= 1'b0;
            s2_q <= 1'b0;
            t_q <= 1'b0;
            xodd_q <= 1'b0;
            yodd_q <= 1'b0;
            row_q[0] <= 5'd0;
            row_q[1] <= 5'd0;
            half_v_q <= 2'b00;
            ord_v_q <= 1'b0;
            ref_valid <= 1'b0;
            ref_stage <= 1'b0;
            ref_ord <= 6'd0;
            luma_we <= 4'd0;
        end else begin
            if (pass_start) begin
                run_q <= 1'b1;
                fin_q <= pass_final;
                cnt_q <= {4'd0, pass_final, 2'd0};
                s1_q <= pass_x == 3'sd0 || pass_x == -3'sd1 || pass_x == 3'sd3;
                s2_q <= pass_x > 3'sd0;
                t_q <= pass_y != 3'sd0;
                xodd_q <= pass_x[0];
                yodd_q <= pass_y[0];
                row_q[0] <= {4'd0, pass_final} + {4'd0, pass_y >= 3'sd2} - {4'd0, pass_y == -3'sd3};
                row_q[1] <= {4'd0, pass_final} - {4'd0, pass_y[2]};
            end else if (run_q) begin
                cnt_q <= cnt_q + 7'd1;
                if (cnt_q[1:0] == 2'd3) begin
                    row_q[0] <= row_q[0] + 5'd1;
                    row_q[1] <= row_q[1] + 5'd1;
                end
                if (cnt_q == 7'd67) run_q <= 1'b0;
            end

            half_v_q <= {half_v_q[0], h_we && h_row != 5'd0};
            ref_valid <= half_v_q[1] || (out_rd && !fin_q);
            ref_stage <= !half_v_q[1];
            ord_v_q <= half_v_q[1] || out_rd;
            ref_ord <= ord_v_q ? ref_ord + 6'd1 : 6'd0;
            luma_we <= (run_q && fin_q) ? 4'b0001 << grp : 4'b0000;
        end
    end
    assign ref_col = ref_ord[1:0] ^ {2{ref_stage && s2_q}};
    assign luma_row = ref_ord[5:2];

    // ---- Plane memory ----
    // Group q stores columns 4*q+1..4*q+4. Separate memories supply the outer columns.
    // Read right to left for positive horizontal offsets, left to right otherwise. This leaves
    // the shared fifth column in d_q from the preceding group after the first group of each row.
    // Store complements in d_q to round the quarter samples with a shift.
    logic [7:0] d_q [4][5];
    for (genvar p = 0; p < 4; p++) begin : g_plane
        (* ram_style = "distributed" *) logic [31:0] group_mem [128];
        wire [4:0] row = run_q ? row_q[p / 2] : x_row[p];
        wire [6:0] addr = {run_q ? grp : x_half[p], row};
        always_ff @(posedge clk) if (x_we[p]) group_mem[addr] <= x_data[p][39:8];
        wire [31:0] rd = group_mem[addr];
        wire [7:0] edge_rd;
        if (p % 2 == 0) begin : g_edge2     // Phases 0 and 3 supply columns 0 and 17 in lane 0.
            (* ram_style = "distributed" *) logic [7:0] edge_mem [64];
            wire [5:0] edge_addr = {run_q ? s2_q : x_half[p][1], row};
            always_ff @(posedge clk)
                if (x_we[p] && x_half[p][1] == x_half[p][0]) edge_mem[edge_addr] <= x_data[p][7:0];
            assign edge_rd = edge_mem[edge_addr];
        end else begin : g_edge1            // column 0
            (* ram_style = "distributed" *) logic [7:0] edge_mem [32];
            always_ff @(posedge clk)
                if (x_we[p] && x_half[p] == 2'd0) edge_mem[row] <= x_data[p][7:0];
            assign edge_rd = edge_mem[row];
        end
        always_ff @(posedge clk) begin
            d_q[p][0] <= s2_q ? ~rd[7:0] : (first ? ~edge_rd : d_q[p][4]);
            for (int j = 1; j < 4; j++) d_q[p][j] <= s2_q ? ~rd[8*j +: 8] : ~rd[8*(j - 1) +: 8];
            // b and j have no column 17 and no use for this entry with s2 = 1.
            d_q[p][4] <= (s2_q && p % 2 == 0) ? (first ? ~edge_rd : d_q[p][0]) : ~rd[31:24];
        end
    end

    // ---- Quarter samples ----
    // For refinement, t_q selects the centre row (G and b, or h and j). Within it s1_q selects
    // a whole column or a horizontal half position. Diagonals average b and h.
    // Four clocks of delay supply the corresponding group from the row above.
    (* keep = "true" *) logic [7:0] odd_c [5], even_c [5];  // b or j and G or h along the centre row.
    (* keep = "true" *) logic [7:0] gb_c [4], hj_c [4];     // G or b and h or j along the centre column.
    (* keep = "true" *) logic [7:0] b_up [5], h_up [5];     // b and h for the upper diagonals
    (* shreg_extract = "no" *) logic [7:0] diag_q [4][5];   // the lower row's h or b, 1 .. 4 clocks ago
    (* shreg_extract = "no" *) logic [7:0] low_q [4][4];    // its centre column likewise
    // ((255-x) + (255-y)) >> 1 equals 255 - ((x+y+1) >> 1).
    // Nine bits hold each pair sum, so carries cannot cross lanes in a packed addition.
    logic [3:0][8:0] ax [8], ay [8], asum [8];      // [candidate][lane]
    logic [7:0] one [4];

    always_comb begin
        for (int k = 0; k < 5; k++) begin
            odd_c[k]  = t_q ? d_q[3][k] : d_q[1][k];
            even_c[k] = t_q ? d_q[2][k] : d_q[0][k];
            b_up[k]   = t_q ? diag_q[3][k] : d_q[1][k];
            h_up[k]   = t_q ? d_q[2][k] : diag_q[3][k];
        end
        for (int a = 0; a < 4; a++) begin
            gb_c[a] = s1_q ? d_q[0][a + 1] : d_q[1][a];
            hj_c[a] = s1_q ? d_q[2][a + 1] : d_q[3][a];
            ax[0][a] = {1'b0, b_up[a]};          ay[0][a] = {1'b0, s1_q ? h_up[a + 1] : h_up[a]};
            ax[1][a] = {1'b0, low_q[3][a]};      ay[1][a] = {1'b0, t_q ? hj_c[a] : gb_c[a]};
            ax[2][a] = {1'b0, h_up[a + 1]};      ay[2][a] = {1'b0, s1_q ? b_up[a + 1] : b_up[a]};
            ax[3][a] = {1'b0, odd_c[a]};         ay[3][a] = {1'b0, s1_q ? even_c[a + 1] : even_c[a]};
            ax[4][a] = {1'b0, even_c[a + 1]};    ay[4][a] = {1'b0, s1_q ? odd_c[a + 1] : odd_c[a]};
            ax[5][a] = {1'b0, d_q[1][a]};        ay[5][a] = {1'b0, s1_q ? d_q[2][a + 1] : d_q[2][a]};
            ax[6][a] = {1'b0, gb_c[a]};          ay[6][a] = {1'b0, hj_c[a]};
            ax[7][a] = {1'b0, d_q[2][a + 1]};    ay[7][a] = {1'b0, s1_q ? d_q[1][a + 1] : d_q[1][a]};
        end
        for (int g = 0; g < 8; g++) asum[g] = ax[g] + ay[g];
        for (int a = 0; a < 4; a++) begin
            // The final vector's low bits select a plane sample or an average along one or both axes.
            case ({yodd_q, xodd_q})
                2'b00:   one[a] = ~(t_q ? hj_c[a] : gb_c[a]);
                2'b01:   one[a] = ~asum[3][a][8:1];
                2'b10:   one[a] = ~asum[6][a][8:1];
                default: one[a] = ~asum[5][a][8:1];
            endcase
            for (int g = 0; g < 8; g++) quarter_avg[8*(4*g + a) +: 8] = asum[g][a][8:1];
            luma_data[8*a +: 8] = one[a];
        end
    end

    always_ff @(posedge clk) begin
        for (int k = 0; k < 5; k++) diag_q[0][k] <= t_q ? d_q[1][k] : d_q[2][k];
        for (int a = 0; a < 4; a++) low_q[0][a] <= t_q ? gb_c[a] : hj_c[a];
        for (int s = 1; s < 4; s++) begin
            diag_q[s] <= diag_q[s - 1];
            low_q[s] <= low_q[s - 1];
        end
    end

    // ---- Half samples ----
    // Meet j(r+1) with h(r+1) delayed 3 clocks and with j(r) and h(r) delayed 4 and 7 clocks.
    // b(r+1) arrives three input rows and three filter clocks earlier. Only h lanes 1..4 are used.
    (* shreg_extract = "no" *) logic [31:0] h_dly_q [7];
    (* shreg_extract = "no" *) logic [39:0] j_dly_q [4];
    logic [39:0] b_dly_q [15];
    always_ff @(posedge clk) begin
        h_dly_q[0] <= h_data[39:8];
        j_dly_q[0] <= j_data;
        b_dly_q[0] <= b_data;
        for (int s = 1; s < 7; s++) h_dly_q[s] <= h_dly_q[s - 1];
        for (int s = 1; s < 4; s++) j_dly_q[s] <= j_dly_q[s - 1];
        for (int s = 1; s < 15; s++) b_dly_q[s] <= b_dly_q[s - 1];
    end
    // The low word is the upper left prediction and the high word is the lower right.
    assign half_rows = {j_data[39:8], h_dly_q[2], j_data[31:0],
                        b_dly_q[14][39:8], b_dly_q[14][31:0],
                        j_dly_q[3][39:8], h_dly_q[6], j_dly_q[3][31:0]};

`ifndef SYNTHESIS
    // Check pass offsets and exclude overlapping reads, writes and half-sample work.
    always_ff @(posedge clk) begin
        if (!rst && !rst_q) begin
            if (pass_start && run_q)
                $fatal(1, "subpel_planes: restart during pass at read index %0d", cnt_q);
            if (pass_start && (pass_x == -3'sd4 || pass_y == -3'sd4 || (!pass_final && (pass_x[0] || pass_y[0]))))
                $fatal(1, "subpel_planes: pass centre (%0d, %0d) out of range (final %b)", pass_x, pass_y, pass_final);
            if ((run_q || pass_start) && half_v_q != 2'b00)
                $fatal(1, "subpel_planes: half stage during a pass");
            if (run_q && x_we != 4'd0)
                $fatal(1, "subpel_planes: plane write (%b) in the clock of a pass read", x_we);
        end
    end
`endif
endmodule

`default_nettype wire
