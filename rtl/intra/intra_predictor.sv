// Copyright 2026 Mark Gajevskis
// SPDX-License-Identifier: Apache-2.0

// Generate four I16 luma or intra chroma prediction samples per clock.
// Raise start while idle with the modes, availability flags and edges valid. The rising
// start captures them. After 60 setup clocks for DC means and an output register stage,
// the first beat can transfer 62 clocks after start. Wait for the last transfer to restart.
//
// Each beat carries one row of a 4x4 block in the block order of the standard. The stream
// contains 64 Y beats, 16 Cb and 16 Cr. I4x4 uses only the chroma predictions here.
// While pred_ready is low the valid row holds. pred_beat_next advances on a transfer
// and wraps to zero after the final row.

`default_nettype none

module intra_predictor (
    input  wire        clk,
    input  wire        rst,
    // Luma modes 0, 1, 2 select vertical, horizontal, DC. Chroma uses DC, horizontal, vertical.
    input  wire        start,
    input  wire  [1:0] i16_mode,
    input  wire  [1:0] chroma_mode,
    input  wire        top_av,          // the macroblock above exists
    input  wire        left_av,         // the macroblock on the left exists
    // Reconstructed neighbours in increasing column or row order.
    input  wire  [7:0] top_y   [16],
    input  wire  [7:0] left_y  [16],
    input  wire  [7:0] top_cb  [8],
    input  wire  [7:0] left_cb [8],
    input  wire  [7:0] top_cr  [8],
    input  wire  [7:0] left_cr [8],
    // Output row and the beat index to request from synchronous source memory.
    input  wire        pred_ready,
    output logic       pred_valid,
    output logic [1:0] pred_plane,      // 0 Y, 1 Cb, 2 Cr
    output logic [7:0] pred_px [4],
    output logic [6:0] pred_beat_next
);
    import block_mapping_pkg::*;

    localparam logic [6:0] LAST_BEAT  = 7'd95;
    localparam logic [5:0] SETUP_LAST = 6'd59;

    function automatic logic [1:0] plane_of(input logic [6:0] beat);
        return beat < 7'd64 ? 2'd0 : beat < 7'd80 ? 2'd1 : 2'd2;
    endfunction

    // ---- Edge capture ----
    // Pack top then left neighbours for each plane. A sustained start triggers only once.
    logic       start_q;
    logic       setup_q;                // the means are being computed
    logic       active_q;               // beats are being shown
    logic [5:0] step_q;                 // clock of the set-up
    wire        setup_done = setup_q && step_q == SETUP_LAST;

    logic [1:0] i16_mode_q, chroma_mode_q;
    logic       top_av_q, left_av_q;
    logic [7:0] edge_q [64];            // 16 groups of four neighbours, see below

    always_ff @(posedge clk) begin
        if (rst) begin
            start_q <= 1'b0;
            setup_q <= 1'b0;
            step_q  <= 6'd0;
        end else begin
            start_q <= start;
            if (setup_q) begin
                step_q <= step_q + 6'd1;
                if (setup_done)
                    setup_q <= 1'b0;
            end else if (start && !start_q && !active_q) begin
                setup_q       <= 1'b1;
                step_q        <= 6'd0;
                i16_mode_q    <= i16_mode;
                chroma_mode_q <= chroma_mode;
                top_av_q      <= top_av;
                left_av_q     <= left_av;
                for (int i = 0; i < 16; i++) begin
                    edge_q[i]      <= top_y[i];       // groups  0 to  3
                    edge_q[16 + i] <= left_y[i];      // groups  4 to  7
                end
                for (int i = 0; i < 8; i++) begin
                    edge_q[32 + i] <= top_cb[i];      // groups  8 and  9
                    edge_q[40 + i] <= left_cb[i];     // groups 10 and 11
                    edge_q[48 + i] <= top_cr[i];      // groups 12 and 13
                    edge_q[56 + i] <= left_cr[i];     // groups 14 and 15
                end
            end
        end
    end

    // ---- DC sums by setup clock ----
    // Read one four-sample group and save it for directional prediction in the same clock.
    //
    //        group read    sum of four    accumulated    mean stored
    //   Y      0 to  7       1 to  8        2 to  9          10
    //   Cb     8 to 11       9 to 12       16 to 19       17 to 20
    //   Cr    28 to 31      29 to 32       36 to 39       37 to 40
    //
    // Cb and Cr share the four sum registers, so finish the Cb means before reading Cr.
    localparam logic [5:0] Y_MEAN = 6'd10, CB_ADD = 6'd16, CR_ADD = 6'd36;

    wire        read_group = step_q <= 6'd11 || (step_q >= 6'd28 && step_q <= 6'd31);
    wire [3:0]  group = step_q[3:0];
    wire [31:0] group_px = {edge_q[{group, 2'd3}], edge_q[{group, 2'd2}],
                            edge_q[{group, 2'd1}], edge_q[{group, 2'd0}]};

    (* ram_style = "distributed" *) logic [31:0] edge_words [0:15];
    always_ff @(posedge clk)
        if (setup_q && read_group)
            edge_words[group] <= group_px;

    // Form two pair sums, then shift in their sum. For chroma the four registers
    // hold the two halves of the top edge followed by the two halves of the left edge.
    logic       group_read_q;
    logic [8:0] pair0_q, pair1_q;
    logic [9:0] above0_q, above1_q, left0_q, left1_q;
    always_ff @(posedge clk) begin
        if (rst) begin
            group_read_q <= 1'b0;
            pair0_q  <= '0;
            pair1_q  <= '0;
            left1_q  <= '0;
            left0_q  <= '0;
            above1_q <= '0;
            above0_q <= '0;
        end else if (setup_q) begin
            group_read_q <= read_group;
            if (read_group) begin
                pair0_q <= {1'b0, group_px[7:0]} + {1'b0, group_px[15:8]};
                pair1_q <= {1'b0, group_px[23:16]} + {1'b0, group_px[31:24]};
            end
            if (group_read_q) begin
                left1_q  <= {1'b0, pair0_q} + {1'b0, pair1_q};
                left0_q  <= left1_q;
                above1_q <= left0_q;
                above0_q <= above1_q;
            end
        end
    end

    // ---- DC edge selection ----
    // Luma uses every available edge. With both edges present the top-right chroma
    // block uses only the top and the bottom-left only the left. The other two use both.
    wire add_y = (top_av_q  && step_q >= 6'd2 && step_q <= 6'd5) ||
                 (left_av_q && step_q >= 6'd6 && step_q <= 6'd9);
    wire add_c = (step_q >= CB_ADD && step_q < CB_ADD + 6'd4) ||
                 (step_q >= CR_ADD && step_q < CR_ADD + 6'd4);
    wire [1:0] quad = step_q[1:0];
    wire       use_above = top_av_q  && (!left_av_q || quad != 2'd2);
    wire       use_left  = left_av_q && (!top_av_q  || quad != 2'd1);
    wire [9:0] above_sum = use_above ? (quad[0] ? above1_q : above0_q) : 10'd0;
    wire [9:0] left_sum  = use_left  ? (quad[1] ? left1_q  : left0_q)  : 10'd0;

    // Scale each four-sample chroma sum by four to share the luma divisor of 16 or 32.
    // Keep one fractional bit for rounding. With neither edge available use 128.
    logic [12:0] sum_q;                 // at most 32 * 255
    logic        both_q;                // two edges
    wire [12:0] sum_a = add_c ? {1'b0, above_sum, 2'b0} : sum_q;
    wire [12:0] sum_b = add_c ? {1'b0, left_sum, 2'b0} : {3'b0, left1_q};
    wire [8:0]  half_units = both_q ? sum_q[12:4] : sum_q[11:3];
    wire [7:0]  mean = (top_av_q || left_av_q) ? half_units[8:1] + {7'd0, half_units[0]} : 8'd128;

    logic [7:0] mean_y_q, mean_cb_q [4], mean_cr_q [4];
    always_ff @(posedge clk) begin
        if (rst) begin
            sum_q    <= '0;
            both_q   <= 1'b0;
            mean_y_q <= 8'd0;
            for (int i = 0; i < 4; i++) begin
                mean_cb_q[i] <= 8'd0;
                mean_cr_q[i] <= 8'd0;
            end
        end else if (setup_q) begin
            if (step_q == 6'd0)
                sum_q <= '0;
            else if (add_y || add_c)
                sum_q <= sum_a + sum_b;
            both_q <= add_c ? use_above && use_left : top_av_q && left_av_q;
            if (step_q == Y_MEAN)
                mean_y_q <= mean;
            for (int i = 0; i < 4; i++) begin
                if (step_q == CB_ADD + 6'd1 + 6'(i))
                    mean_cb_q[i] <= mean;
                if (step_q == CR_ADD + 6'd1 + 6'(i))
                    mean_cr_q[i] <= mean;
            end
        end
    end

    // ---- Prediction in block order ----
    // A vertical row copies four top samples. A horizontal row repeats one left
    // sample. DC repeats the selected mean.
    logic [6:0] read_beat_q;
    logic [7:0] read_px [4];

    wire        is_chroma = read_beat_q >= 7'd64;
    wire        is_cr = plane_of(read_beat_q) == 2'd2;
    wire        horizontal = (is_chroma ? chroma_mode_q : i16_mode_q) == 2'd1;
    wire        dc = (is_chroma ? chroma_mode_q : i16_mode_q) == (is_chroma ? 2'd0 : 2'd2);
    // The block row selects a group on the left and the block column a group above.
    wire [3:0]  place = is_chroma ? CHROMA_SPEC_BI_BJ[read_beat_q[3:2]] : LUMA_SPEC_BI_BJ[read_beat_q[5:2]];
    wire [1:0]  along = horizontal ? place[3:2] : place[1:0];
    wire [31:0] edge_word = edge_words[is_chroma ? {1'b1, is_cr, horizontal, along[0]}
                                                 : {1'b0, horizontal, along}];
    always_comb
        for (int i = 0; i < 4; i++)
            if (dc)
                read_px[i] = !is_chroma ? mean_y_q
                           : is_cr ? mean_cr_q[read_beat_q[3:2]] : mean_cb_q[read_beat_q[3:2]];
            else
                read_px[i] = horizontal ? edge_word[{read_beat_q[1:0], 3'b0} +: 8] : edge_word[8*i +: 8];

    // ---- Output pipeline ----
    // Setup preloads beat zero. Keep the following beat in next_px_q and advance
    // both registers together so a stall also holds the synchronous source address.
    logic [6:0] beat_q;                 // the beat shown while pred_valid
    logic [7:0] next_px_q [4];

    always_comb begin
        pred_beat_next = beat_q;
        if (pred_valid && pred_ready)
            pred_beat_next = beat_q == LAST_BEAT ? 7'd0 : beat_q + 7'd1;
        if (rst)
            pred_beat_next = 7'd0;
    end

    always_ff @(posedge clk) begin
        if (rst) begin
            active_q    <= 1'b0;
            beat_q      <= 7'd0;
            read_beat_q <= 7'd0;
            pred_valid  <= 1'b0;
            pred_plane  <= 2'd0;
            for (int i = 0; i < 4; i++) begin
                pred_px[i]   <= 8'd0;
                next_px_q[i] <= 8'd0;
            end
        end else if (setup_done) begin
            active_q    <= 1'b1;
            read_beat_q <= 7'd1;
            for (int i = 0; i < 4; i++)
                next_px_q[i] <= read_px[i];
        end else if (pred_valid && pred_ready && beat_q == LAST_BEAT) begin
            active_q    <= 1'b0;
            beat_q      <= 7'd0;
            read_beat_q <= 7'd0;
            pred_valid  <= 1'b0;
        end else if (active_q && (!pred_valid || pred_ready)) begin
            beat_q      <= pred_beat_next;
            read_beat_q <= read_beat_q + 7'd1;
            pred_valid  <= 1'b1;
            pred_plane  <= plane_of(pred_beat_next);
            for (int i = 0; i < 4; i++) begin
                pred_px[i]   <= next_px_q[i];
                next_px_q[i] <= read_px[i];
            end
        end
    end

`ifndef SYNTHESIS
    // Reject plane prediction on an accepted start.
    always_ff @(posedge clk)
        if (!rst && start && !start_q && !active_q && !setup_q && (i16_mode == 2'd3 || chroma_mode == 2'd3))
            $fatal(1, "intra_predictor: mode 3 requests unsupported plane prediction");
`endif
endmodule

`default_nettype wire
