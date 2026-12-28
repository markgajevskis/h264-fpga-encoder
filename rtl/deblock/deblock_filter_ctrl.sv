// Copyright 2026 Mark Gajevskis
// SPDX-License-Identifier: Apache-2.0

// Schedule H.264 deblocking of reconstructed intra, P16x16 and skip macroblocks in raster order.
// Filter vertical edges in batches of eight rows, then horizontal edges in groups of four
// columns. Edge zero crosses a macroblock boundary and is omitted at the picture border.
// Below a refresh band, issue the upper boundary as usual with strength zero.
// The p side lies to the left or above. The filtered q side feeds the next edge as its p side.
// Send completed left and upper strips, then the interior. Save the right and bottom strips
// until the next macroblock and row respectively, or send them at the picture borders.
// Pulse frame_start before presenting work. Hold work_valid, the slot and its parameters
// until work_release. Slot and context reads take one clock. The edge pipeline accepts one line
// per clock and returns it five clocks later. Output stalls can delay issue and slot release.
// Slot release can precede output acceptance. frame_done follows the last transfer by one clock.

`default_nettype none

module deblock_filter_ctrl #(
    parameter int W_MBS = 80,
    parameter int H_MBS = 45,
    localparam int MB_X_W = ($clog2(W_MBS) > 1) ? $clog2(W_MBS) : 1,
    localparam int MB_Y_W = ($clog2(H_MBS) > 1) ? $clog2(H_MBS) : 1,
    localparam int X_W = ($clog2(16 * W_MBS) > 1) ?
                         $clog2(16 * W_MBS) : 1,
    localparam int Y_W = ($clog2(16 * H_MBS) > 1) ?
                         $clog2(16 * H_MBS) : 1,
    localparam int Y_CTX_AW = ($clog2(16 * W_MBS) > 1) ?
                             $clog2(16 * W_MBS) : 1,
    localparam int C_CTX_AW = ($clog2(8 * W_MBS) > 1) ?
                             $clog2(8 * W_MBS) : 1,
    localparam int QP_CTX_AW = ($clog2(W_MBS) > 1) ? $clog2(W_MBS) : 1
) (
    input  wire                    clk,
    input  wire                    rst,
    input  wire                    frame_start,
    // The slot supplies a luma non-zero flag per 4x4 block in raster order and one motion vector.
    input  wire                    work_valid,
    output logic                   work_release,
    input  wire [MB_X_W-1:0]       work_mb_x,
    input  wire [MB_Y_W-1:0]       work_mb_y,
    input  wire [5:0]              work_effective_qpy,
    input  wire                    work_inter,
    input  wire                    work_unfiltered_top,
    input  wire signed [15:0]      work_mv_l0_x,
    input  wire signed [15:0]      work_mv_l0_y,
    input  wire [15:0]             work_luma_nz_4x4,
    // Read and write four horizontal samples per word, leftmost in bits 31..24.
    output logic                   work_rd_en,
    output logic [1:0]             work_rd_plane,
    output logic [5:0]             work_rd_addr,
    input  wire [31:0]             work_rd_data,
    output logic                   work_wr_en,
    output logic [1:0]             work_wr_plane,
    output logic [5:0]             work_wr_addr,
    output logic [31:0]            work_wr_data,
    // Bottom samples by column, top sample first. Store four luma rows and two per chroma plane.
    output logic                   ctx_y_re,
    output logic [Y_CTX_AW-1:0]    ctx_y_raddr,
    input  wire [31:0]             ctx_y_rdata,
    output logic                   ctx_y_we,
    output logic [Y_CTX_AW-1:0]    ctx_y_waddr,
    output logic [31:0]            ctx_y_wdata,
    output logic                   ctx_cb_re,
    output logic [C_CTX_AW-1:0]    ctx_cb_raddr,
    input  wire [15:0]             ctx_cb_rdata,
    output logic                   ctx_cb_we,
    output logic [C_CTX_AW-1:0]    ctx_cb_waddr,
    output logic [15:0]            ctx_cb_wdata,
    output logic                   ctx_cr_re,
    output logic [C_CTX_AW-1:0]    ctx_cr_raddr,
    input  wire [15:0]             ctx_cr_rdata,
    output logic                   ctx_cr_we,
    output logic [C_CTX_AW-1:0]    ctx_cr_waddr,
    output logic [15:0]            ctx_cr_wdata,
    // Luma QP of the previous row, indexed by macroblock column.
    output logic                   ctx_qp_re,
    output logic [QP_CTX_AW-1:0]   ctx_qp_raddr,
    input  wire [5:0]              ctx_qp_rdata,
    output logic                   ctx_qp_we,
    output logic [QP_CTX_AW-1:0]   ctx_qp_waddr,
    output logic [5:0]             ctx_qp_wdata,
    // Hold each write until final_ready. Coordinates count samples in the selected plane.
    // final_keep is 1111 for four samples or 1100 for the two high bytes.
    output logic                   final_valid,
    input  wire                    final_ready,
    output logic [1:0]             final_plane,
    output logic [X_W-1:0]         final_x,
    output logic [Y_W-1:0]         final_y,
    output logic [31:0]            final_pixels,
    output logic [3:0]             final_keep,
    output logic                   final_frame_last,
    output logic                   frame_done,
    // Early scheduling hint and an invalid-state flag cleared by reset or frame_start.
    output wire                    work_release_soon,
    output logic                   controller_fault
);

    localparam logic [1:0] PLANE_Y  = 2'd0;
    localparam logic [1:0] PLANE_CB = 2'd1;
    localparam logic [1:0] PLANE_CR = 2'd2;

    // ---- Sample layout ----
    // Memory words start at the high byte. The edge pipeline numbers samples from index zero.
    function automatic logic [31:0] reverse_bytes(input logic [31:0] value);
        reverse_bytes = {value[7:0], value[15:8], value[23:16], value[31:24]};
    endfunction

    function automatic logic [7:0] word_byte(
        input logic [31:0] value,
        input logic [1:0] lane
    );
        case (lane)
            2'd0: word_byte = value[31:24];
            2'd1: word_byte = value[23:16];
            2'd2: word_byte = value[15:8];
            default: word_byte = value[7:0];
        endcase
    endfunction

    function automatic logic [31:0] replace_byte(
        input logic [31:0] value,
        input logic [1:0] lane,
        input logic [7:0] new_byte
    );
        begin
            replace_byte = value;
            case (lane)
                2'd0: replace_byte[31:24] = new_byte;
                2'd1: replace_byte[23:16] = new_byte;
                2'd2: replace_byte[15:8] = new_byte;
                default: replace_byte[7:0] = new_byte;
            endcase
        end
    endfunction

    function automatic logic [5:0] scratch_addr(
        input logic [1:0] plane,
        input logic [3:0] row,
        input logic [1:0] word_in_row
    );
        if (plane == PLANE_Y)
            scratch_addr = {row, 2'b00} + 6'(word_in_row);
        else
            scratch_addr = {1'b0, row, 1'b0} + 6'(word_in_row[0]);
    endfunction

    // ---- Edge thresholds ----
    // Map luma QP to chroma QP with zero offset. The H.264 mapping is linear below 30.
    function automatic logic [5:0] qp_chroma_lut(input logic [5:0] qp_y);
        case (qp_y)
            6'd30: qp_chroma_lut = 6'd29;  6'd31: qp_chroma_lut = 6'd30;
            6'd32: qp_chroma_lut = 6'd31;  6'd33: qp_chroma_lut = 6'd32;
            6'd34: qp_chroma_lut = 6'd32;  6'd35: qp_chroma_lut = 6'd33;
            6'd36: qp_chroma_lut = 6'd34;  6'd37: qp_chroma_lut = 6'd34;
            6'd38: qp_chroma_lut = 6'd35;  6'd39: qp_chroma_lut = 6'd35;
            6'd40: qp_chroma_lut = 6'd36;  6'd41: qp_chroma_lut = 6'd36;
            6'd42: qp_chroma_lut = 6'd37;  6'd43: qp_chroma_lut = 6'd37;
            6'd44: qp_chroma_lut = 6'd37;  6'd45: qp_chroma_lut = 6'd38;
            6'd46: qp_chroma_lut = 6'd38;  6'd47: qp_chroma_lut = 6'd38;
            6'd48: qp_chroma_lut = 6'd39;  6'd49: qp_chroma_lut = 6'd39;
            6'd50: qp_chroma_lut = 6'd39;  6'd51: qp_chroma_lut = 6'd39;
            default: qp_chroma_lut = qp_y;
        endcase
    endfunction

    // With both filter offsets zero, the edge QP indexes alpha and beta directly.
    function automatic logic [7:0] alpha_lut(input logic [5:0] idx);
        case (idx)
            6'd16: alpha_lut = 8'd4;    6'd17: alpha_lut = 8'd4;
            6'd18: alpha_lut = 8'd5;    6'd19: alpha_lut = 8'd6;
            6'd20: alpha_lut = 8'd7;    6'd21: alpha_lut = 8'd8;
            6'd22: alpha_lut = 8'd9;    6'd23: alpha_lut = 8'd10;
            6'd24: alpha_lut = 8'd12;   6'd25: alpha_lut = 8'd13;
            6'd26: alpha_lut = 8'd15;   6'd27: alpha_lut = 8'd17;
            6'd28: alpha_lut = 8'd20;   6'd29: alpha_lut = 8'd22;
            6'd30: alpha_lut = 8'd25;   6'd31: alpha_lut = 8'd28;
            6'd32: alpha_lut = 8'd32;   6'd33: alpha_lut = 8'd36;
            6'd34: alpha_lut = 8'd40;   6'd35: alpha_lut = 8'd45;
            6'd36: alpha_lut = 8'd50;   6'd37: alpha_lut = 8'd56;
            6'd38: alpha_lut = 8'd63;   6'd39: alpha_lut = 8'd71;
            6'd40: alpha_lut = 8'd80;   6'd41: alpha_lut = 8'd90;
            6'd42: alpha_lut = 8'd101;  6'd43: alpha_lut = 8'd113;
            6'd44: alpha_lut = 8'd127;  6'd45: alpha_lut = 8'd144;
            6'd46: alpha_lut = 8'd162;  6'd47: alpha_lut = 8'd182;
            6'd48: alpha_lut = 8'd203;  6'd49: alpha_lut = 8'd226;
            6'd50: alpha_lut = 8'd255;  6'd51: alpha_lut = 8'd255;
            default: alpha_lut = 8'd0;
        endcase
    endfunction

    function automatic logic [4:0] beta_lut(input logic [5:0] idx);
        case (idx)
            6'd16: beta_lut = 5'd2;    6'd17: beta_lut = 5'd2;
            6'd18: beta_lut = 5'd2;    6'd19: beta_lut = 5'd3;
            6'd20: beta_lut = 5'd3;    6'd21: beta_lut = 5'd3;
            6'd22: beta_lut = 5'd3;    6'd23: beta_lut = 5'd4;
            6'd24: beta_lut = 5'd4;    6'd25: beta_lut = 5'd4;
            6'd26: beta_lut = 5'd6;    6'd27: beta_lut = 5'd6;
            6'd28: beta_lut = 5'd7;    6'd29: beta_lut = 5'd7;
            6'd30: beta_lut = 5'd8;    6'd31: beta_lut = 5'd8;
            6'd32: beta_lut = 5'd9;    6'd33: beta_lut = 5'd9;
            6'd34: beta_lut = 5'd10;   6'd35: beta_lut = 5'd10;
            6'd36: beta_lut = 5'd11;   6'd37: beta_lut = 5'd11;
            6'd38: beta_lut = 5'd12;   6'd39: beta_lut = 5'd12;
            6'd40: beta_lut = 5'd13;   6'd41: beta_lut = 5'd13;
            6'd42: beta_lut = 5'd14;   6'd43: beta_lut = 5'd14;
            6'd44: beta_lut = 5'd15;   6'd45: beta_lut = 5'd15;
            6'd46: beta_lut = 5'd16;   6'd47: beta_lut = 5'd16;
            6'd48: beta_lut = 5'd17;   6'd49: beta_lut = 5'd17;
            6'd50: beta_lut = 5'd18;   6'd51: beta_lut = 5'd18;
            default: beta_lut = 5'd0;
        endcase
    endfunction

    // Each row packs the clipping limits for strengths 3, 2 and 1 from high to low.
    function automatic logic [4:0] tc0_lut(
        input logic [5:0] idx,
        input logic [3:0] bs
    );
        logic [14:0] values;
        begin
        case (idx)
            6'd17, 6'd18, 6'd19, 6'd20:
                values = {5'd1, 5'd0, 5'd0};
            6'd21, 6'd22: values = {5'd1, 5'd1, 5'd0};
            6'd23, 6'd24, 6'd25, 6'd26:
                values = {5'd1, 5'd1, 5'd1};
            6'd27, 6'd28, 6'd29, 6'd30:
                values = {5'd2, 5'd1, 5'd1};
            6'd31, 6'd32: values = {5'd3, 5'd2, 5'd1};
            6'd33: values = {5'd3, 5'd2, 5'd2};
            6'd34: values = {5'd4, 5'd2, 5'd2};
            6'd35, 6'd36: values = {5'd4, 5'd3, 5'd2};
            6'd37: values = {5'd5, 5'd3, 5'd3};
            6'd38, 6'd39: values = {5'd6, 5'd4, 5'd3};
            6'd40: values = {5'd7, 5'd5, 5'd4};
            6'd41: values = {5'd8, 5'd5, 5'd4};
            6'd42: values = {5'd9, 5'd6, 5'd4};
            6'd43: values = {5'd10, 5'd7, 5'd5};
            6'd44: values = {5'd11, 5'd8, 5'd6};
            6'd45: values = {5'd13, 5'd8, 5'd6};
            6'd46: values = {5'd14, 5'd10, 5'd7};
            6'd47: values = {5'd16, 5'd11, 5'd8};
            6'd48: values = {5'd18, 5'd12, 5'd9};
            6'd49: values = {5'd20, 5'd13, 5'd10};
            6'd50: values = {5'd23, 5'd15, 5'd11};
            6'd51: values = {5'd25, 5'd17, 5'd13};
            default: values = 15'd0;
        endcase
        case (bs)
            4'd1: tc0_lut = values[4:0];
            4'd2: tc0_lut = values[9:5];
            4'd3: tc0_lut = values[14:10];
            default: tc0_lut = 5'd0;
        endcase
        end
    endfunction

    // ---- Boundary strength ----
    // A difference of four quarter samples on either axis counts as a motion discontinuity.
    function automatic logic mv_diff_ge4(
        input logic signed [15:0] a,
        input logic signed [15:0] b
    );
        logic signed [16:0] delta;
        begin
            delta = $signed({a[15], a}) - $signed({b[15], b});
            mv_diff_ge4 = (delta >= 17'sd4) || (delta <= -17'sd4);
        end
    endfunction

    // Edge zero uses the neighbour's saved flags. Intra coding takes priority over non-zero
    // residuals, which in turn take priority over a motion discontinuity.
    function automatic logic [3:0] derive_luma_bs(
        input logic direction_h,
        input logic [1:0] edge_idx,
        input logic [1:0] segment,
        input logic q_inter,
        input logic ext_p_inter,
        input logic [15:0] q_nz,
        input logic [3:0] ext_p_nz,
        input logic ext_mv_diff
    );
        logic p_nz, q_block_nz;
        logic [3:0] p_index, q_index;
        begin
            if (direction_h) begin
                q_index = {edge_idx, segment};
                p_index = {edge_idx - 2'd1, segment};
            end else begin
                q_index = {segment, edge_idx};
                p_index = {segment, edge_idx - 2'd1};
            end
            p_nz = (edge_idx == 2'd0) ? ext_p_nz[segment] : q_nz[p_index];
            q_block_nz = q_nz[q_index];

            if ((edge_idx == 2'd0) && (!ext_p_inter || !q_inter))
                derive_luma_bs = 4'd4;
            else if ((edge_idx != 2'd0) && !q_inter)
                derive_luma_bs = 4'd3;
            else if (p_nz || q_block_nz)
                derive_luma_bs = 4'd2;
            // Internal edges have the same motion vector on both sides.
            else if (edge_idx == 2'd0 && ext_mv_diff)
                derive_luma_bs = 4'd1;
            else
                derive_luma_bs = 4'd0;
        end
    endfunction

    // ---- Filter schedule ----
    // Each tag identifies the plane, direction, edge and line at writeback.

    localparam int TAG_W = 9;
    localparam int FIFO_DEPTH = 8;
    localparam int FIFO_W = 1 + 2 + 4 + X_W + Y_W + 32;

    typedef enum logic [3:0] {
        S_IDLE, S_TOP_QP,
        S_V_SETUP, S_V_RUN,
        S_H_SETUP, S_H_RUN,
        S_MEM_WALK, S_QP_RELEASE,
        S_FLUSH_SETUP, S_FLUSH_LOAD, S_FLUSH_EMIT
    } state_t;

    (* fsm_encoding = "one_hot" *) state_t state_q;

    // Keep the left neighbour in registers and one top neighbour per macroblock column.
    logic [MB_X_W-1:0] mb_x_q;
    logic [MB_Y_W-1:0] mb_y_q;
    logic [5:0] qpy_q, above_qp_q, left_qp_q;
    logic unfiltered_top_q;
    logic mb_inter_q, above_inter_q, left_inter_q;
    logic signed [15:0] mb_mv_x_q, mb_mv_y_q;
    logic signed [15:0] above_mv_x_q, above_mv_y_q;
    logic signed [15:0] left_mv_x_q, left_mv_y_q;
    logic [15:0] mb_luma_nz_q;
    logic [3:0] above_nz_bottom_q, left_nz_right_q;
    (* ram_style = "distributed" *) logic inter_row_mem_q [0:W_MBS-1];
    (* ram_style = "block" *) logic [35:0] motion_row [0:W_MBS-1];
    logic [35:0] above_motion_q;
    assign {above_mv_x_q, above_mv_y_q, above_nz_bottom_q} = above_motion_q;
    always_ff @(posedge clk) begin
        if (!rst && !frame_start && state_q == S_QP_RELEASE)
            motion_row[mb_x_q] <= {mb_mv_x_q, mb_mv_y_q, mb_luma_nz_q[15:12]};
    end

    always_ff @(posedge clk) begin
        if (rst || frame_start)
            above_motion_q <= '0;
        else if (state_q == S_IDLE && work_valid)
            above_motion_q <= motion_row[work_mb_x];
    end

    // Horizontal setup replaces the left boundary parameters only after all vertical results return.
    logic [5:0] qp_y_int_q, qp_y_boundary_q;
    logic [5:0] qp_c_int_q, qp_c_boundary_q;
    wire edge_setup = state_q == S_V_SETUP || state_q == S_H_SETUP;
    wire edge_h = state_q == S_H_SETUP || state_q == S_H_RUN;
    wire [5:0] neighbour_qp = edge_h ? above_qp_q : left_qp_q;

    // Compare X on setup and Y on the first load clock, before any issue.
    logic mv_y_pending_q, boundary_mv_diff_q;
    wire signed [15:0] neighbour_mv = edge_h ?
        (edge_setup ? above_mv_x_q : above_mv_y_q) :
        (edge_setup ? left_mv_x_q : left_mv_y_q);
    wire signed [15:0] current_mv = edge_setup ? mb_mv_x_q : mb_mv_y_q;
    wire axis_diff = mv_diff_ge4(neighbour_mv, current_mv);

    wire v_first_c = (mb_x_q != '0) ? 1'b0 : 1'b1;
    wire h_first_c = (mb_y_q != '0) ? 1'b0 : 1'b1;
    wire [1:0] v_first_e = {1'b0, v_first_c};
    wire [1:0] h_first_e = {1'b0, h_first_c};

    // ---- Sample windows ----
    // Alternate banks for successive eight-row batches. At the left picture border pin_mem
    // holds the first p words. The horizontal pass reuses it for columns from above.
    (* ram_style = "distributed" *) logic [31:0] v_in_mem [0:7];
    (* ram_style = "distributed" *) logic [31:0] pin_mem [0:7];
    (* ram_style = "distributed" *) logic [31:0] v_chain0_mem [0:7];
    (* ram_style = "distributed" *) logic [31:0] v_chain1_mem [0:7];
    logic v_in_we, v_pin_we, v_ch0_we, v_ch1_we;

    // Only the first internal edge at the top picture border needs h_in_q[0..3].
    logic [31:0] h_in_q [0:7];
    logic [31:0] h_out_q [0:7];

    // Split the right strip so p and q rows can be saved on the same clock.
    (* ram_style = "distributed" *) logic [31:0] left_y_lo_mem_q [0:11];
    (* ram_style = "distributed" *) logic [31:0] left_y_hi_mem_q [0:3];
    (* ram_style = "distributed" *) logic [15:0] left_cb_lo_mem_q [0:3];
    (* ram_style = "distributed" *) logic [15:0] left_cb_hi_mem_q [0:3];
    (* ram_style = "distributed" *) logic [15:0] left_cr_lo_mem_q [0:3];
    (* ram_style = "distributed" *) logic [15:0] left_cr_hi_mem_q [0:3];

    // Filtering the left boundary also updates the left neighbour's bottom right corner.
    logic [31:0] patch_q [0:3];
    logic patch_active_q;
    logic [1:0] patch_cnt_q;
    logic [1:0] patch_plane_q;

    // ---- Vertical reads and issue ----
    // Separate counters distinguish requests, returned words, issued lines and results.
    logic [1:0] ld_plane_q;
    logic ld_b_q, ld_p_q, ld_done_q;
    logic [1:0] ld_e_q;
    logic [2:0] ld_r_q;
    logic load_pending_q;
    logic ld_rsp_is_p_q;
    logic [2:0] ld_rsp_r_q;
    logic [6:0] ld_cnt_q, ld_req_cnt_q;
    logic [1:0] buf_busy_q;

    logic [1:0] nx_plane_q;
    logic nx_b_q, nx_done_q;
    logic [1:0] nx_e_q;
    logic [2:0] nx_r_q;
    logic [6:0] is_cnt_q, out_cnt_q;

    logic is_valid_q, is_dir_q;
    logic [1:0] plane_q, edge_q, group_q;
    logic batch_q;
    logic [3:0] issue_q;
    logic [6:0] is_idx_q;
    logic [7:0] edge_alpha_q;
    logic [4:0] edge_beta_q;
    logic [4:0] edge_tc0_bs1_q, edge_tc0_bs2_q, edge_tc0_bs3_q;

    // Save the last q words of each batch until the work slot write port is free.
    logic [1:0] defer_active_q;
    logic [2:0] defer_cnt_q [0:1];
    logic [1:0] defer_plane_q [0:1];
    logic defer_b_q [0:1];
    logic defer_head_q;

    // ---- Horizontal groups ----
    // Load four rows, or eight for the first internal edge at the top of the picture. After the
    // last response, and once there is room for the output, issue four consecutive columns.
    logic h_ld_active_q, h_loaded_q, h_load_pending_q, h_done_q;
    logic [1:0] h_ld_plane_q, h_ld_e_q, h_ld_g_q;
    logic [3:0] h_ld_n_q, h_ld_cnt_q, h_ld_rsp_q, h_ld_rsp_idx_q;
    logic [2:0] ctx_req_q, ctx_rsp_q;
    logic ctx_pending_q;
    logic [2:0] ctx_tag_q;
    logic [1:0] h_cur_plane_q, h_cur_e_q, h_cur_g_q;
    logic [1:0] h_c_q;
    logic [6:0] h_in_total_q, h_out_total_q;
    // Write four p rows and, on the last chroma edge, row 4. Chroma filtering leaves row 5 intact.
    logic ret_active_q;
    logic [2:0] ret_cnt_q;
    logic [1:0] ret_plane_q, ret_e_q, ret_g_q;

    // ---- Final samples ----
    // Delay the coordinates with the slot read. A separate pass handles the right picture edge.
    logic mem_right_q, mem_done_q, mem_rsp_valid_q, mem_rsp_right_q;
    logic [1:0] mem_plane_q, mem_word_q, mem_rsp_plane_q, mem_rsp_word_q;
    logic [3:0] mem_row_q, mem_rsp_row_q;

    // The bottom luma rows have four groups per macroblock. The group count must fit in nine bits.
    if (4 * W_MBS > 511) begin : g_w_mbs
        $fatal(1, "deblock_filter_ctrl: picture width of %0d macroblocks exceeds 127", W_MBS);
    end
    logic [1:0] flush_plane_q, flush_row_q;
    logic [8:0] flush_group_q;
    logic [31:0] flush_word_q;

    // Credits count unreserved entries, including the effect of writes in flight.
    (* ram_style = "distributed" *) logic [FIFO_W-1:0] fifo_mem [0:FIFO_DEPTH-1];
    logic [2:0] fifo_wr_q, fifo_rd_q;
    logic [3:0] fifo_cnt_q, credit_q;
    logic fifo_push, fifo_pop;
    logic [FIFO_W-1:0] fifo_wdata, fifo_rdata;
    logic [3:0] reserve_c;

    logic pipe_in_valid, pipe_out_valid;
    logic [TAG_W-1:0] pipe_in_tag, pipe_out_tag;
    logic pipe_is_chroma;
    logic [3:0] pipe_bs;
    logic [7:0] pipe_alpha;
    logic [4:0] pipe_beta, pipe_tc0;
    logic [3:0][7:0] pipe_p, pipe_q;
    logic [3:0][7:0] pipe_p_out, pipe_q_out;
    logic       pipe_direction_h_c;
    logic [1:0] pipe_luma_edge_c, pipe_luma_segment_c;

    deblock_edge_pipe #(.TAG_W(TAG_W)) u_edge_pipe (
        .clk(clk), .rst(rst), .in_valid(pipe_in_valid),
        .in_tag(pipe_in_tag), .is_chroma(pipe_is_chroma),
        .bS(pipe_bs), .alpha(pipe_alpha), .beta(pipe_beta), .tc0(pipe_tc0),
        .p(pipe_p), .q(pipe_q), .out_valid(pipe_out_valid),
        .out_tag(pipe_out_tag), .p_out(pipe_p_out), .q_out(pipe_q_out)
    );

    // Decode the line as a bank and row for vertical work or a group and column for horizontal work.
    wire [1:0] o_plane = pipe_out_tag[8:7];
    wire       o_dir   = pipe_out_tag[6];
    wire [1:0] o_e     = pipe_out_tag[5:4];
    wire [3:0] o_line  = pipe_out_tag[3:0];
    wire       o_buf   = o_line[3];
    wire [2:0] o_r     = o_line[2:0];
    wire       o_b     = (o_plane == PLANE_Y) ? o_buf : 1'b0;
    wire [3:0] o_row   = {o_b, o_r};
    wire [1:0] o_g     = o_line[3:2];
    wire [1:0] o_c     = o_line[1:0];
    wire [1:0] o_last_e = (o_plane == PLANE_Y) ? 2'd3 : 2'd1;
    // Ignore results outside the matching pass because frame_start leaves the pipeline running.
    wire o_v_valid = pipe_out_valid && !o_dir && (state_q == S_V_RUN);
    wire o_h_valid = pipe_out_valid && o_dir && (state_q == S_H_RUN);
    wire o_emit_c = (o_plane == PLANE_Y) ? (o_row < 4'd12) : (o_r < 3'd6);
    wire [31:0] o_p_word = (o_plane == PLANE_Y || o_e != 2'd0)
                         ? reverse_bytes(pipe_p_out)
                         : {pipe_p_out[2], pipe_p_out[3], 16'd0};
    wire [31:0] o_q_word = reverse_bytes(pipe_q_out);

    // ---- Traversal order ----
    // For vertical edges, revisit a row after eight issues so the previous q result is available.
    function automatic logic [8:0] v_next(
        input logic [1:0] plane, input logic b, input logic [1:0] e,
        input logic [2:0] r, input logic [1:0] e_first
    );
        logic [1:0] e_last;
        begin
            e_last = (plane == PLANE_Y) ? 2'd3 : 2'd1;
            if (r != 3'd7)
                v_next = {1'b0, plane, b, e, r + 3'd1};
            else if (e != e_last)
                v_next = {1'b0, plane, b, e + 2'd1, 3'd0};
            else if (plane == PLANE_Y && !b)
                v_next = {1'b0, plane, 1'b1, e_first, 3'd0};
            else if (plane != PLANE_CR)
                v_next = {1'b0, plane + 2'd1, 1'b0, e_first, 3'd0};
            else
                v_next = {1'b1, PLANE_Y, 1'b0, e_first, 3'd0};
        end
    endfunction

    function automatic logic v_buf_of(input logic [1:0] plane, input logic b);
        v_buf_of = (plane == PLANE_Y) ? b : (plane == PLANE_CR);
    endfunction

    // For horizontal edges, finish a four-column group from top to bottom before moving right.
    function automatic logic [6:0] h_next(
        input logic [1:0] plane, input logic [1:0] g, input logic [1:0] e,
        input logic [1:0] e_first
    );
        logic [1:0] e_last, g_last;
        begin
            e_last = (plane == PLANE_Y) ? 2'd3 : 2'd1;
            g_last = (plane == PLANE_Y) ? 2'd3 : 2'd1;
            if (e != e_last)
                h_next = {1'b0, plane, g, e + 2'd1};
            else if (g != g_last)
                h_next = {1'b0, plane, g + 2'd1, e_first};
            else if (plane != PLANE_CR)
                h_next = {1'b0, plane + 2'd1, 2'd0, e_first};
            else
                h_next = {1'b1, PLANE_Y, 2'd0, e_first};
        end
    endfunction

    // ---- Issue conditions ----
    // A vertical line needs a returned q word and, if it finishes a left strip word, a credit.
    wire nx_buf_c = v_buf_of(nx_plane_q, nx_b_q);
    wire nx_emit_c = (nx_e_q == 2'd0) &&
                     ((nx_plane_q == PLANE_Y) ? ({nx_b_q, nx_r_q} < 4'd12)
                                              : (nx_r_q < 3'd6));
    wire nx_ready_c = (state_q == S_V_RUN) && !nx_done_q
                    && (is_cnt_q != ld_cnt_q)
                    && (!nx_emit_c || credit_q != 4'd0);

    // Keep reads within the eight-row window. At the left picture border read p before q.
    wire ld_buf_c = v_buf_of(ld_plane_q, ld_b_q);
    wire ld_needs_p_c = (ld_e_q == v_first_e) && v_first_c;
    wire ld_batch_start_c = (ld_e_q == v_first_e) && (ld_r_q == 3'd0) && !ld_p_q;
    wire ld_ready_c = (state_q == S_V_RUN) && !ld_done_q
                    && (7'(ld_req_cnt_q - is_cnt_q) < 7'd8)
                    && (!ld_batch_start_c || !buf_busy_q[ld_buf_c]);
    wire ld_is_p_c = ld_needs_p_c && !ld_p_q;
    wire [1:0] ld_word_c = ld_is_p_c ? (ld_e_q - 2'd1) : ld_e_q;
    wire [3:0] ld_row_c = {(ld_plane_q == PLANE_Y) ? ld_b_q : 1'b0, ld_r_q};

    // Reserve all four luma or two chroma writes before starting a top boundary group.
    wire [3:0] h_need_c = (h_cur_plane_q == PLANE_Y) ? 4'd4 : 4'd2;
    wire h_issue_ready_c = (state_q == S_H_RUN) && !h_done_q && h_loaded_q
                         && (h_c_q != 2'd0 || h_cur_e_q != 2'd0
                             || credit_q >= h_need_c);

    wire issue_y = edge_h ? h_cur_plane_q == PLANE_Y : nx_plane_q == PLANE_Y;
    wire issue_boundary = edge_h ? h_cur_e_q == 2'd0 : nx_e_q == 2'd0;
    wire [5:0] issue_qp = issue_y ?
        (issue_boundary ? qp_y_boundary_q : qp_y_int_q) :
        (issue_boundary ? qp_c_boundary_q : qp_c_int_q);
    wire [3:0] h_ld_row_c = (h_ld_n_q == 4'd8) ? h_ld_cnt_q
                                               : ({h_ld_e_q, 2'b00} + h_ld_cnt_q);
    wire [1:0] ret_last_e = (ret_plane_q == PLANE_Y) ? 2'd3 : 2'd1;
    wire [1:0] ret_last_g = (ret_plane_q == PLANE_Y) ? 2'd3 : 2'd1;
    wire [3:0] ret_row_c = {ret_e_q, 2'b00} - 4'd4 + {1'b0, ret_cnt_q};
    wire [2:0] ret_len_c = (ret_plane_q != PLANE_Y && ret_e_q == 2'd1)
                         ? 3'd5 : 3'd4;
    wire ret_head_c = ret_active_q && !ret_cnt_q[2];

    // ---- Edge inputs ----
    // The issue register selects both the samples and the corresponding luma segment.
    logic [31:0] v_in_rdata, pin_rdata, v_chain_rdata, left_y_rdata;
    logic [15:0] left_c_rdata;
    always_comb begin
        logic [3:0] lrow;
        lrow = {batch_q, issue_q[2:0]};
        v_in_rdata = v_in_mem[issue_q[2:0]];
        pin_rdata = pin_mem[issue_q[2:0]];
        v_chain_rdata = batch_q ? v_chain1_mem[issue_q[2:0]]
                                : v_chain0_mem[issue_q[2:0]];
        left_y_rdata = (lrow < 4'd12) ? left_y_lo_mem_q[lrow]
                                      : left_y_hi_mem_q[lrow[1:0]];
        if (plane_q == PLANE_CB)
            left_c_rdata = issue_q[2] ? left_cb_hi_mem_q[issue_q[1:0]]
                                      : left_cb_lo_mem_q[issue_q[1:0]];
        else
            left_c_rdata = issue_q[2] ? left_cr_hi_mem_q[issue_q[1:0]]
                                      : left_cr_lo_mem_q[issue_q[1:0]];
    end

    always_comb begin
        logic [31:0] p_word;
        logic [31:0] q_word;
        pipe_in_valid = is_valid_q;
        pipe_is_chroma = (plane_q != PLANE_Y);
        pipe_direction_h_c = is_dir_q;
        pipe_in_tag = is_dir_q
            ? {plane_q, 1'b1, edge_q, group_q, issue_q[1:0]}
            : {plane_q, 1'b0, edge_q, batch_q, issue_q[2:0]};
        // Chroma edges 0 and 1 use luma edges 0 and 2. Two chroma lines share a strength.
        pipe_luma_edge_c = (plane_q == PLANE_Y)
            ? edge_q : ((edge_q == 2'd0) ? 2'd0 : 2'd2);
        if (!pipe_direction_h_c)
            pipe_luma_segment_c = (plane_q == PLANE_Y)
                ? {batch_q, issue_q[2]} : issue_q[2:1];
        else
            pipe_luma_segment_c = (plane_q == PLANE_Y)
                ? group_q : {group_q[0], issue_q[1]};
        pipe_bs = derive_luma_bs(
            pipe_direction_h_c,
            pipe_luma_edge_c,
            pipe_luma_segment_c,
            mb_inter_q,
            pipe_direction_h_c ? above_inter_q : left_inter_q,
            mb_luma_nz_q,
            pipe_direction_h_c ? above_nz_bottom_q : left_nz_right_q,
            boundary_mv_diff_q
        );
        if (unfiltered_top_q && pipe_direction_h_c && edge_q == 0)
            pipe_bs = 4'd0;
        pipe_alpha = edge_alpha_q;
        pipe_beta = edge_beta_q;
        case (pipe_bs)
            4'd1: pipe_tc0 = edge_tc0_bs1_q;
            4'd2: pipe_tc0 = edge_tc0_bs2_q;
            4'd3: pipe_tc0 = edge_tc0_bs3_q;
            default: pipe_tc0 = 5'd0;
        endcase
        pipe_p = '0;
        pipe_q = '0;
        p_word = 32'd0;
        q_word = 32'd0;
        // Vertical edges use whole words. Horizontal edges gather a byte from each row.
        // On external chroma edges only the two p samples nearest the edge are needed.
        if (!is_dir_q) begin
            q_word = v_in_rdata;
            if (edge_q == 2'd0)
                p_word = (plane_q == PLANE_Y) ? left_y_rdata
                                              : {left_c_rdata, 16'd0};
            else if (edge_q == v_first_e)
                p_word = pin_rdata;
            else
                p_word = v_chain_rdata;
            if (plane_q != PLANE_Y && edge_q == 2'd0) begin
                pipe_p = {p_word[23:16], p_word[31:24], 16'd0};
                pipe_q = reverse_bytes(q_word);
            end else begin
                pipe_p = reverse_bytes(p_word);
                pipe_q = reverse_bytes(q_word);
            end
        end else begin
            for (int i = 0; i < 4; i++) begin
                pipe_p[i] = (edge_q == 2'd0) ? word_byte(pin_rdata, i[1:0]) :
                            (edge_q == h_first_e) ? word_byte(h_in_q[i], issue_q[1:0]) :
                                                    word_byte(h_out_q[4 + i], issue_q[1:0]);
                pipe_q[i] = word_byte(h_in_q[4 + i], issue_q[1:0]);
            end
        end
    end

    // ---- Memory ports and output routing ----
    // Form plane coordinates from the macroblock origin. Chroma has half the luma resolution.
    logic defer_drain_c;
    logic mem_read_c;
    logic flush_push_c;
    always_comb begin
        logic [Y_CTX_AW-1:0] y_mb_base;
        logic [C_CTX_AW-1:0] c_mb_base;
        logic [X_W-1:0] lx, cx;
        logic [Y_W-1:0] ly, cy;
        logic [1:0] mem_word_sel;
        logic [1:0] lane;
        logic head;

        y_mb_base = Y_CTX_AW'(mb_x_q) << 4;
        c_mb_base = C_CTX_AW'(mb_x_q) << 3;
        lx = X_W'(mb_x_q) << 4;
        ly = Y_W'(mb_y_q) << 4;
        cx = X_W'(mb_x_q) << 3;
        cy = Y_W'(mb_y_q) << 3;
        head = defer_head_q;
        lane = 2'd0;

        work_release = 1'b0;
        work_rd_en = 1'b0; work_rd_plane = PLANE_Y; work_rd_addr = 6'd0;
        work_wr_en = 1'b0; work_wr_plane = PLANE_Y;
        work_wr_addr = 6'd0; work_wr_data = 32'd0;
        ctx_y_re = 1'b0; ctx_y_raddr = '0;
        ctx_y_we = 1'b0; ctx_y_waddr = '0; ctx_y_wdata = 32'd0;
        ctx_cb_re = 1'b0; ctx_cb_raddr = '0;
        ctx_cb_we = 1'b0; ctx_cb_waddr = '0; ctx_cb_wdata = 16'd0;
        ctx_cr_re = 1'b0; ctx_cr_raddr = '0;
        ctx_cr_we = 1'b0; ctx_cr_waddr = '0; ctx_cr_wdata = 16'd0;
        ctx_qp_re = 1'b0; ctx_qp_raddr = QP_CTX_AW'(mb_x_q);
        ctx_qp_we = 1'b0; ctx_qp_waddr = QP_CTX_AW'(mb_x_q);
        ctx_qp_wdata = qpy_q;
        fifo_push = 1'b0;
        fifo_wdata = '0;
        reserve_c = 4'd0;
        defer_drain_c = 1'b0;
        mem_read_c = 1'b0;
        flush_push_c = 1'b0;
        mem_word_sel = 2'd0;

        if (state_q == S_IDLE && work_valid && work_mb_y != '0) begin
            ctx_qp_re = 1'b1;
            ctx_qp_raddr = QP_CTX_AW'(work_mb_x);
        end

        if (ld_ready_c) begin
            work_rd_en = 1'b1;
            work_rd_plane = ld_plane_q;
            work_rd_addr = scratch_addr(ld_plane_q, ld_row_c, ld_word_c);
        end else if (state_q == S_H_RUN && h_ld_active_q
                     && h_ld_cnt_q < h_ld_n_q) begin
            work_rd_en = 1'b1;
            work_rd_plane = h_ld_plane_q;
            work_rd_addr = scratch_addr(h_ld_plane_q, h_ld_row_c, h_ld_g_q);
        end else if (state_q == S_MEM_WALK && !mem_done_q
                     && credit_q != 4'd0) begin
            mem_read_c = 1'b1;
            work_rd_en = 1'b1;
            work_rd_plane = mem_plane_q;
            mem_word_sel = mem_right_q ?
                ((mem_plane_q == PLANE_Y) ? 2'd3 : 2'd1) : mem_word_q;
            work_rd_addr = scratch_addr(mem_plane_q, mem_row_q, mem_word_sel);
            reserve_c = 4'd1;
        end

        // Read one column per clock from above, or from the last row during the bottom flush.
        if (state_q == S_H_RUN && h_ld_active_q && h_ld_e_q == 2'd0
            && ctx_req_q < 3'd4) begin
            if (h_ld_plane_q == PLANE_Y) begin
                ctx_y_re = 1'b1;
                ctx_y_raddr = y_mb_base + (Y_CTX_AW'(h_ld_g_q) << 2)
                            + Y_CTX_AW'(ctx_req_q);
            end else if (h_ld_plane_q == PLANE_CB) begin
                ctx_cb_re = 1'b1;
                ctx_cb_raddr = c_mb_base + (C_CTX_AW'(h_ld_g_q) << 2)
                             + C_CTX_AW'(ctx_req_q);
            end else begin
                ctx_cr_re = 1'b1;
                ctx_cr_raddr = c_mb_base + (C_CTX_AW'(h_ld_g_q) << 2)
                             + C_CTX_AW'(ctx_req_q);
            end
        end
        if (state_q == S_FLUSH_LOAD && ctx_req_q < 3'd4) begin
            if (flush_plane_q == PLANE_Y) begin
                ctx_y_re = 1'b1;
                ctx_y_raddr = (Y_CTX_AW'(flush_group_q) << 2) + Y_CTX_AW'(ctx_req_q);
            end else if (flush_plane_q == PLANE_CB) begin
                ctx_cb_re = 1'b1;
                ctx_cb_raddr = (C_CTX_AW'(flush_group_q) << 2) + C_CTX_AW'(ctx_req_q);
            end else begin
                ctx_cr_re = 1'b1;
                ctx_cr_raddr = (C_CTX_AW'(flush_group_q) << 2) + C_CTX_AW'(ctx_req_q);
            end
        end

        // Internal p results take priority over the last q words waiting in the vertical buffers.
        if (o_v_valid && o_e != 2'd0) begin
            work_wr_en = 1'b1;
            work_wr_plane = o_plane;
            work_wr_addr = scratch_addr(o_plane, o_row, o_e - 2'd1);
            work_wr_data = o_p_word;
        end else if (ret_active_q && ret_e_q != 2'd0) begin
            work_wr_en = 1'b1;
            work_wr_plane = ret_plane_q;
            work_wr_addr = scratch_addr(ret_plane_q, ret_row_c, ret_g_q);
            work_wr_data = h_out_q[ret_cnt_q];
        end else if (defer_active_q[head]) begin
            defer_drain_c = 1'b1;
            work_wr_en = 1'b1;
            work_wr_plane = defer_plane_q[head];
            work_wr_addr = scratch_addr(
                defer_plane_q[head], {defer_b_q[head], defer_cnt_q[head]},
                (defer_plane_q[head] == PLANE_Y) ? 2'd3 : 2'd1);
            work_wr_data = head ? v_chain1_mem[defer_cnt_q[head]]
                               : v_chain0_mem[defer_cnt_q[head]];
        end

        // Update the left neighbour's corner or save the current bottom strip, one column at a time.
        if (patch_active_q) begin
            lane = patch_cnt_q;
            if (patch_plane_q == PLANE_Y) begin
                ctx_y_we = 1'b1;
                ctx_y_waddr = y_mb_base - Y_CTX_AW'(4) + Y_CTX_AW'(patch_cnt_q);
                ctx_y_wdata = {word_byte(patch_q[0], lane),
                               word_byte(patch_q[1], lane),
                               word_byte(patch_q[2], lane),
                               word_byte(patch_q[3], lane)};
            end else if (patch_plane_q == PLANE_CB) begin
                ctx_cb_we = 1'b1;
                ctx_cb_waddr = c_mb_base - C_CTX_AW'(2) + C_CTX_AW'(patch_cnt_q);
                ctx_cb_wdata = {word_byte(patch_q[2], lane),
                                word_byte(patch_q[3], lane)};
            end else begin
                ctx_cr_we = 1'b1;
                ctx_cr_waddr = c_mb_base - C_CTX_AW'(2) + C_CTX_AW'(patch_cnt_q);
                ctx_cr_wdata = {word_byte(patch_q[2], lane),
                                word_byte(patch_q[3], lane)};
            end
        end else if (ret_head_c && ret_e_q == ret_last_e) begin
            lane = ret_cnt_q[1:0];
            if (ret_plane_q == PLANE_Y) begin
                ctx_y_we = 1'b1;
                ctx_y_waddr = y_mb_base + (Y_CTX_AW'(ret_g_q) << 2)
                            + Y_CTX_AW'(ret_cnt_q[1:0]);
                ctx_y_wdata = {word_byte(h_out_q[4], lane),
                               word_byte(h_out_q[5], lane),
                               word_byte(h_out_q[6], lane),
                               word_byte(h_out_q[7], lane)};
            end else if (ret_plane_q == PLANE_CB) begin
                ctx_cb_we = 1'b1;
                ctx_cb_waddr = c_mb_base + (C_CTX_AW'(ret_g_q) << 2)
                             + C_CTX_AW'(ret_cnt_q[1:0]);
                ctx_cb_wdata = {word_byte(h_out_q[6], lane),
                                word_byte(h_out_q[7], lane)};
            end else begin
                ctx_cr_we = 1'b1;
                ctx_cr_waddr = c_mb_base + (C_CTX_AW'(ret_g_q) << 2)
                             + C_CTX_AW'(ret_cnt_q[1:0]);
                ctx_cr_wdata = {word_byte(h_out_q[6], lane),
                                word_byte(h_out_q[7], lane)};
            end
        end

        if (state_q == S_QP_RELEASE) begin
            ctx_qp_we = 1'b1;
            work_release = 1'b1;
        end

        if (o_v_valid && o_e == 2'd0 && o_emit_c) begin
            fifo_push = 1'b1;
            fifo_wdata = (o_plane == PLANE_Y)
                ? {1'b0, o_plane, 4'b1111, X_W'(lx - X_W'(4)),
                   Y_W'(ly + Y_W'(o_row)), o_p_word}
                : {1'b0, o_plane, 4'b1100, X_W'(cx - X_W'(2)),
                   Y_W'(cy + Y_W'(o_r)), o_p_word};
        end else if (ret_head_c && ret_e_q == 2'd0
                     && (ret_plane_q == PLANE_Y || ret_cnt_q[1])) begin
            fifo_push = 1'b1;
            fifo_wdata = (ret_plane_q == PLANE_Y)
                ? {1'b0, ret_plane_q, 4'b1111,
                   X_W'(lx + (X_W'(ret_g_q) << 2)),
                   Y_W'(ly - Y_W'(4) + Y_W'(ret_cnt_q)), h_out_q[ret_cnt_q]}
                : {1'b0, ret_plane_q, 4'b1111,
                   X_W'(cx + (X_W'(ret_g_q) << 2)),
                   Y_W'(cy - Y_W'(2) + Y_W'(ret_cnt_q[0])), h_out_q[ret_cnt_q]};
        end else if (mem_rsp_valid_q) begin
            fifo_push = 1'b1;
            if (!mem_rsp_right_q) begin
                if (mem_rsp_plane_q == PLANE_Y)
                    fifo_wdata = {1'b0, mem_rsp_plane_q, 4'b1111,
                                  X_W'(lx + (X_W'(mem_rsp_word_q) << 2)),
                                  Y_W'(ly + Y_W'(mem_rsp_row_q)), work_rd_data};
                else
                    fifo_wdata = {1'b0, mem_rsp_plane_q,
                                  (mem_rsp_word_q == 2'd0) ? 4'b1111 : 4'b1100,
                                  X_W'(cx + (X_W'(mem_rsp_word_q) << 2)),
                                  Y_W'(cy + Y_W'(mem_rsp_row_q)), work_rd_data};
            end else begin
                if (mem_rsp_plane_q == PLANE_Y)
                    fifo_wdata = {1'b0, mem_rsp_plane_q, 4'b1111,
                                  X_W'(lx + X_W'(12)),
                                  Y_W'(ly + Y_W'(mem_rsp_row_q)), work_rd_data};
                else
                    fifo_wdata = {1'b0, mem_rsp_plane_q, 4'b1100,
                                  X_W'(cx + X_W'(6)),
                                  Y_W'(cy + Y_W'(mem_rsp_row_q)),
                                  {work_rd_data[15:0], 16'd0}};
            end
        end else if (state_q == S_FLUSH_EMIT && credit_q != 4'd0) begin
            flush_push_c = 1'b1;
            fifo_push = 1'b1;
            reserve_c = 4'd1;
            fifo_wdata = {
                (flush_plane_q == PLANE_CR) && (flush_row_q == 2'd1)
                    && (flush_group_q == 9'(2 * W_MBS - 1)),
                flush_plane_q, 4'b1111,
                X_W'(flush_group_q) << 2,
                (flush_plane_q == PLANE_Y)
                    ? Y_W'(Y_W'(H_MBS * 16 - 4) + Y_W'(flush_row_q))
                    : Y_W'(Y_W'(H_MBS * 8 - 2) + Y_W'(flush_row_q)),
                flush_word_q};
        end

        // Account for results that will enter the queue after the edge pipeline delay.
        if (nx_ready_c && nx_emit_c)
            reserve_c = 4'd1;
        if (h_issue_ready_c && h_c_q == 2'd0 && h_cur_e_q == 2'd0)
            reserve_c = h_need_c;
    end

    assign fifo_rdata = fifo_mem[fifo_rd_q];
    assign final_valid = (fifo_cnt_q != 4'd0);
    assign fifo_pop = final_valid && final_ready;
    assign {final_frame_last, final_plane, final_keep, final_x, final_y,
            final_pixels} = fifo_rdata;

    // The tail can start preparing another macroblock during horizontal chroma work or readout.
    // Output stalls can delay release, so this hint cannot authorise a row transfer.
    assign work_release_soon =
        ((state_q == S_H_RUN) && (h_cur_plane_q != PLANE_Y)) ||
        (state_q == S_MEM_WALK) || (state_q == S_QP_RELEASE);

    // ---- Local storage ----
    // Keep each vertical q result for the next edge or the final writeback of its batch.
    always_comb begin
        v_in_we = 1'b0; v_pin_we = 1'b0;
        v_ch0_we = 1'b0; v_ch1_we = 1'b0;
        if (!rst && !frame_start) begin
            v_in_we = load_pending_q && !ld_rsp_is_p_q;
            v_pin_we = load_pending_q && ld_rsp_is_p_q;
            v_ch0_we = o_v_valid && !o_buf;
            v_ch1_we = o_v_valid && o_buf;
        end
    end

    // Store the upper neighbour's column intact. Bottom flush reads go to flush_word_q.
    wire h_pin_we = !rst && !frame_start && ctx_pending_q && state_q == S_H_RUN;
    wire [31:0] h_pin_word = (h_ld_plane_q == PLANE_Y) ? ctx_y_rdata :
                             {16'd0, (h_ld_plane_q == PLANE_CB) ? ctx_cb_rdata : ctx_cr_rdata};
    wire [2:0] pin_waddr = h_pin_we ? ctx_tag_q : ld_rsp_r_q;

    always_ff @(posedge clk) begin
        if (v_in_we) v_in_mem[ld_rsp_r_q] <= work_rd_data;
        if (v_pin_we || h_pin_we)
            pin_mem[pin_waddr] <= h_pin_we ? h_pin_word : work_rd_data;
        if (v_ch0_we) v_chain0_mem[o_r] <= o_q_word;
        if (v_ch1_we) v_chain1_mem[o_r] <= o_q_word;
        if (fifo_push) fifo_mem[fifo_wr_q] <= fifo_wdata;
    end

    // Only the last group supplies the right strip for the next macroblock.
    always_ff @(posedge clk) begin
        if (!rst && !frame_start && ret_head_c && ret_g_q == ret_last_g) begin
            if (ret_plane_q == PLANE_Y) begin
                if (ret_e_q != 2'd0)
                    left_y_lo_mem_q[ret_row_c] <= h_out_q[ret_cnt_q];
                if (ret_e_q == 2'd3)
                    left_y_hi_mem_q[ret_cnt_q[1:0]] <= h_out_q[{1'b1, ret_cnt_q[1:0]}];
            end else if (ret_plane_q == PLANE_CB) begin
                if (ret_e_q == 2'd1) begin
                    left_cb_lo_mem_q[ret_cnt_q[1:0]] <= h_out_q[ret_cnt_q][15:0];
                    left_cb_hi_mem_q[ret_cnt_q[1:0]] <= h_out_q[{1'b1, ret_cnt_q[1:0]}][15:0];
                end
            end else begin
                if (ret_e_q == 2'd1) begin
                    left_cr_lo_mem_q[ret_cnt_q[1:0]] <= h_out_q[ret_cnt_q][15:0];
                    left_cr_hi_mem_q[ret_cnt_q[1:0]] <= h_out_q[{1'b1, ret_cnt_q[1:0]}][15:0];
                end
            end
        end
    end

`ifndef SYNTHESIS
    // Check that every issue has its inputs and that results cannot overrun their buffers.
    always @(negedge clk) begin
        if (!rst && !frame_start) begin
            if (h_pin_we && (v_pin_we || ctx_tag_q[2]))
                $fatal(1, "deblock_filter_ctrl: invalid first-edge column capture");
            if ((nx_ready_c || h_issue_ready_c) && mv_y_pending_q)
                $fatal(1, "deblock_filter_ctrl: line issued before boundary setup finished");
            if (fifo_push && fifo_cnt_q == 4'(FIFO_DEPTH) && !fifo_pop)
                $fatal(1, "deblock_filter_ctrl: output FIFO overflow");
            if (is_valid_q && !is_dir_q && edge_q != v_first_e
                && !(7'(out_cnt_q + 7'd8) > is_idx_q))
                $fatal(1, "deblock_filter_ctrl: preceding vertical edge result unavailable");
            if (is_valid_q && is_dir_q && edge_q != h_first_e
                && !(7'(h_out_total_q + 7'd4) > is_idx_q))
                $fatal(1, "deblock_filter_ctrl: preceding horizontal edge result unavailable");
            if (o_h_valid && ret_active_q)
                $fatal(1, "deblock_filter_ctrl: horizontal result arrived during row writeback");
            if (o_v_valid && o_e == o_last_e && o_r == 3'd7
                && defer_active_q[o_buf])
                $fatal(1, "deblock_filter_ctrl: vertical buffer reused before writeback finished");
            if (o_v_valid && o_e == 2'd0 && !o_emit_c && patch_active_q)
                $fatal(1, "deblock_filter_ctrl: overlapping updates to the bottom corner");
            if (state_q == S_V_RUN && 7'(ld_req_cnt_q - is_cnt_q) > 7'd8)
                $fatal(1, "deblock_filter_ctrl: vertical read exceeds the eight-row window");
        end
    end
`endif

    // ---- Schedule counters and state ----
    // Reset the pending operations and restore all output credits at the start of each picture.
    always_ff @(posedge clk) begin : seq
        logic [8:0] vn;
        logic [6:0] hn;
        logic [6:0] sum_y, sum_c;

        if (rst || frame_start) begin
            state_q <= S_IDLE;
            mb_x_q <= '0; mb_y_q <= '0;
            qpy_q <= 6'd0; above_qp_q <= 6'd0; left_qp_q <= 6'd0;
            mb_inter_q <= 1'b0;
            unfiltered_top_q <= 1'b0;
            above_inter_q <= 1'b0;
            left_inter_q <= 1'b0;
            mb_mv_x_q <= 16'sd0; mb_mv_y_q <= 16'sd0;
            left_mv_x_q <= 16'sd0; left_mv_y_q <= 16'sd0;
            mb_luma_nz_q <= 16'd0;
            left_nz_right_q <= 4'd0;
            qp_y_int_q <= 6'd0; qp_y_boundary_q <= 6'd0;
            qp_c_int_q <= 6'd0; qp_c_boundary_q <= 6'd0;
            mv_y_pending_q <= 1'b0; boundary_mv_diff_q <= 1'b0;
            patch_active_q <= 1'b0; patch_cnt_q <= 2'd0;
            patch_plane_q <= PLANE_Y;
            ld_plane_q <= PLANE_Y; ld_b_q <= 1'b0; ld_p_q <= 1'b0;
            ld_done_q <= 1'b1; ld_e_q <= 2'd0; ld_r_q <= 3'd0;
            load_pending_q <= 1'b0; ld_rsp_is_p_q <= 1'b0;
            ld_rsp_r_q <= 3'd0;
            ld_cnt_q <= 7'd0; ld_req_cnt_q <= 7'd0; buf_busy_q <= 2'b00;
            nx_plane_q <= PLANE_Y; nx_b_q <= 1'b0; nx_done_q <= 1'b1;
            nx_e_q <= 2'd0; nx_r_q <= 3'd0;
            is_cnt_q <= 7'd0; out_cnt_q <= 7'd0;
            is_valid_q <= 1'b0; is_dir_q <= 1'b0;
            plane_q <= PLANE_Y; edge_q <= 2'd0; group_q <= 2'd0;
            batch_q <= 1'b0; issue_q <= 4'd0; is_idx_q <= 7'd0;
            edge_alpha_q <= 8'd0; edge_beta_q <= 5'd0;
            edge_tc0_bs1_q <= 5'd0; edge_tc0_bs2_q <= 5'd0;
            edge_tc0_bs3_q <= 5'd0;
            defer_active_q <= 2'b00; defer_head_q <= 1'b0;
            for (int i = 0; i < 2; i++) begin
                defer_cnt_q[i] <= 3'd0; defer_plane_q[i] <= PLANE_Y;
                defer_b_q[i] <= 1'b0;
            end
            h_ld_active_q <= 1'b0; h_loaded_q <= 1'b0;
            h_load_pending_q <= 1'b0; h_done_q <= 1'b1;
            h_ld_plane_q <= PLANE_Y; h_ld_e_q <= 2'd0; h_ld_g_q <= 2'd0;
            h_ld_n_q <= 4'd0; h_ld_cnt_q <= 4'd0; h_ld_rsp_q <= 4'd0;
            h_ld_rsp_idx_q <= 4'd0;
            ctx_req_q <= 3'd0; ctx_rsp_q <= 3'd0;
            ctx_pending_q <= 1'b0; ctx_tag_q <= 3'd0;
            h_cur_plane_q <= PLANE_Y; h_cur_e_q <= 2'd0; h_cur_g_q <= 2'd0;
            h_c_q <= 2'd0; h_in_total_q <= 7'd0; h_out_total_q <= 7'd0;
            ret_active_q <= 1'b0; ret_cnt_q <= 3'd0;
            ret_plane_q <= PLANE_Y; ret_e_q <= 2'd0; ret_g_q <= 2'd0;
            mem_right_q <= 1'b0; mem_done_q <= 1'b0;
            mem_rsp_valid_q <= 1'b0; mem_rsp_right_q <= 1'b0;
            mem_plane_q <= PLANE_Y; mem_word_q <= 2'd0;
            mem_rsp_plane_q <= PLANE_Y; mem_rsp_word_q <= 2'd0;
            mem_row_q <= 4'd0; mem_rsp_row_q <= 4'd0;
            flush_plane_q <= PLANE_Y; flush_row_q <= 2'd0;
            flush_group_q <= 9'd0; flush_word_q <= 32'd0;
            fifo_wr_q <= 3'd0; fifo_rd_q <= 3'd0; fifo_cnt_q <= 4'd0;
            credit_q <= 4'(FIFO_DEPTH);
            frame_done <= 1'b0; controller_fault <= 1'b0;
            for (int i = 0; i < 8; i++) begin
                h_in_q[i] <= 32'd0; h_out_q[i] <= 32'd0;
            end
            for (int i = 0; i < 4; i++) patch_q[i] <= 32'd0;
        end else begin
            frame_done <= fifo_pop && final_frame_last;

            // Map each chroma QP before averaging the two sides.
            mv_y_pending_q <= edge_setup;
            if (edge_setup) begin
                sum_y = {1'b0, neighbour_qp} + {1'b0, qpy_q} + 7'd1;
                sum_c = {1'b0, qp_chroma_lut(neighbour_qp)}
                      + {1'b0, qp_chroma_lut(qpy_q)} + 7'd1;
                qp_y_int_q <= qpy_q;
                qp_c_int_q <= qp_chroma_lut(qpy_q);
                qp_y_boundary_q <= sum_y[6:1];
                qp_c_boundary_q <= sum_c[6:1];
                boundary_mv_diff_q <= axis_diff;
            end else if (mv_y_pending_q) begin
                boundary_mv_diff_q <= boundary_mv_diff_q || axis_diff;
            end

            // A transfer returns a credit. A reservation consumes it before the write arrives.
            if (fifo_push) fifo_wr_q <= fifo_wr_q + 3'd1;
            if (fifo_pop) fifo_rd_q <= fifo_rd_q + 3'd1;
            fifo_cnt_q <= fifo_cnt_q + 4'(fifo_push) - 4'(fifo_pop);
            credit_q <= credit_q + 4'(fifo_pop) - reserve_c;

            // ---- Vertical loads ----
            // A q response completes a line. An extra p read does not advance the line count.
            if (load_pending_q && !ld_rsp_is_p_q)
                ld_cnt_q <= ld_cnt_q + 7'd1;

            if (ld_ready_c) begin
                load_pending_q <= 1'b1;
                ld_rsp_is_p_q <= ld_is_p_c;
                ld_rsp_r_q <= ld_r_q;
                if (ld_batch_start_c)
                    buf_busy_q[ld_buf_c] <= 1'b1;
                if (ld_is_p_c) begin
                    ld_p_q <= 1'b1;
                end else begin
                    ld_p_q <= 1'b0;
                    ld_req_cnt_q <= ld_req_cnt_q + 7'd1;
                    vn = v_next(ld_plane_q, ld_b_q, ld_e_q, ld_r_q, v_first_e);
                    ld_done_q <= vn[8];
                    ld_plane_q <= vn[7:6]; ld_b_q <= vn[5];
                    ld_e_q <= vn[4:3]; ld_r_q <= vn[2:0];
                end
            end else begin
                load_pending_q <= 1'b0;
            end

            // ---- Issue ----
            // Register all three limits so the strength can select one alongside the samples.
            is_valid_q <= 1'b0;
            if (nx_ready_c || h_issue_ready_c) begin
                edge_alpha_q <= alpha_lut(issue_qp);
                edge_beta_q <= beta_lut(issue_qp);
                edge_tc0_bs1_q <= tc0_lut(issue_qp, 4'd1);
                edge_tc0_bs2_q <= tc0_lut(issue_qp, 4'd2);
                edge_tc0_bs3_q <= tc0_lut(issue_qp, 4'd3);
            end
            if (nx_ready_c) begin
                is_valid_q <= 1'b1; is_dir_q <= 1'b0;
                plane_q <= nx_plane_q; batch_q <= nx_buf_c;
                edge_q <= nx_e_q; issue_q <= {1'b0, nx_r_q};
                is_idx_q <= is_cnt_q;
                is_cnt_q <= is_cnt_q + 7'd1;
                vn = v_next(nx_plane_q, nx_b_q, nx_e_q, nx_r_q, v_first_e);
                nx_done_q <= vn[8];
                nx_plane_q <= vn[7:6]; nx_b_q <= vn[5];
                nx_e_q <= vn[4:3]; nx_r_q <= vn[2:0];
            end else if (h_issue_ready_c) begin
                is_valid_q <= 1'b1; is_dir_q <= 1'b1;
                plane_q <= h_cur_plane_q; group_q <= h_cur_g_q;
                edge_q <= h_cur_e_q; issue_q <= {2'b00, h_c_q};
                is_idx_q <= h_in_total_q;
                h_in_total_q <= h_in_total_q + 7'd1;
                h_c_q <= h_c_q + 2'd1;
                // The next load starts after column 3. Loading both sides takes eight reads.
                if (h_c_q == 2'd3) begin
                    hn = h_next(h_cur_plane_q, h_cur_g_q, h_cur_e_q, h_first_e);
                    h_done_q <= hn[6];
                    h_cur_plane_q <= hn[5:4]; h_cur_g_q <= hn[3:2];
                    h_cur_e_q <= hn[1:0];
                    h_loaded_q <= 1'b0;
                    if (!hn[6]) begin
                        h_ld_active_q <= 1'b1;
                        h_ld_plane_q <= hn[5:4]; h_ld_g_q <= hn[3:2];
                        h_ld_e_q <= hn[1:0];
                        h_ld_n_q <= (hn[1:0] == h_first_e && h_first_c)
                                    ? 4'd8 : 4'd4;
                        h_ld_cnt_q <= 4'd0; h_ld_rsp_q <= 4'd0;
                        ctx_req_q <= 3'd0; ctx_rsp_q <= 3'd0;
                    end
                end
            end

            // ---- Vertical results ----
            // Collect the bottom corner by row. Schedule the last eight q words for writeback.
            if (o_v_valid) begin
                out_cnt_q <= out_cnt_q + 7'd1;
                if (o_e == 2'd0 && !o_emit_c) begin
                    if (o_plane == PLANE_Y)
                        patch_q[o_r[1:0]] <= o_p_word;
                    else
                        patch_q[{1'b1, o_r[0]}] <= o_p_word;
                    if (o_r == 3'd7) begin
                        patch_active_q <= 1'b1;
                        patch_cnt_q <= 2'd0;
                        patch_plane_q <= o_plane;
                    end
                end
                if (o_e == o_last_e && o_r == 3'd7) begin
                    defer_active_q[o_buf] <= 1'b1;
                    defer_cnt_q[o_buf] <= 3'd0;
                    defer_plane_q[o_buf] <= o_plane;
                    defer_b_q[o_buf] <= o_b;
                end
            end

            // The corner spans four luma columns or two chroma columns.
            if (patch_active_q) begin
                if (patch_cnt_q == ((patch_plane_q == PLANE_Y) ? 2'd3 : 2'd1))
                    patch_active_q <= 1'b0;
                patch_cnt_q <= patch_cnt_q + 2'd1;
            end

            // Free a vertical buffer only after its eighth word reaches the slot.
            if (defer_drain_c) begin
                defer_cnt_q[defer_head_q] <= defer_cnt_q[defer_head_q] + 3'd1;
                if (defer_cnt_q[defer_head_q] == 3'd7) begin
                    defer_active_q[defer_head_q] <= 1'b0;
                    buf_busy_q[defer_head_q] <= 1'b0;
                    defer_head_q <= !defer_head_q;
                end
            end

            // ---- Horizontal loads ----
            // Load eight rows on the first edge at the top picture border and four elsewhere.
            if (state_q == S_H_RUN && h_ld_active_q && h_ld_cnt_q < h_ld_n_q) begin
                h_load_pending_q <= 1'b1;
                h_ld_rsp_idx_q <= (h_ld_n_q == 4'd8) ? h_ld_cnt_q
                                                     : (4'd4 + h_ld_cnt_q);
                h_ld_cnt_q <= h_ld_cnt_q + 4'd1;
            end else begin
                h_load_pending_q <= 1'b0;
            end
            if (h_load_pending_q) begin
                h_in_q[h_ld_rsp_idx_q[2:0]] <= work_rd_data;
                h_ld_rsp_q <= h_ld_rsp_q + 4'd1;
            end
            if (state_q == S_H_RUN && h_ld_active_q && h_ld_e_q == 2'd0
                && ctx_req_q < 3'd4) begin
                ctx_pending_q <= 1'b1;
                ctx_tag_q <= ctx_req_q;
                ctx_req_q <= ctx_req_q + 3'd1;
            end else if (state_q == S_FLUSH_LOAD && ctx_req_q < 3'd4) begin
                ctx_pending_q <= 1'b1;
                ctx_tag_q <= ctx_req_q;
                ctx_req_q <= ctx_req_q + 3'd1;
            end else begin
                ctx_pending_q <= 1'b0;
            end
            if (ctx_pending_q && state_q == S_H_RUN) begin
                ctx_rsp_q <= ctx_rsp_q + 3'd1;
            end
            if (h_ld_active_q && h_load_pending_q
                && (h_ld_rsp_q + 4'd1 == h_ld_n_q)
                && (h_ld_e_q != 2'd0 || (ctx_pending_q && ctx_rsp_q == 3'd3)
                    || ctx_rsp_q == 3'd4)) begin
                h_loaded_q <= 1'b1;
                h_ld_active_q <= 1'b0;
            end

            // ---- Horizontal results ----
            // Collect four columns before writing complete rows. Keep q available as the next p.
            if (o_h_valid) begin
                h_out_total_q <= h_out_total_q + 7'd1;
                for (int i = 0; i < 4; i++) begin
                    h_out_q[i] <= replace_byte(h_out_q[i], o_c, pipe_p_out[i]);
                    h_out_q[4 + i] <= replace_byte(h_out_q[4 + i], o_c, pipe_q_out[i]);
                end
                if (o_c == 2'd3) begin
                    ret_active_q <= 1'b1; ret_cnt_q <= 3'd0;
                    ret_plane_q <= o_plane; ret_g_q <= o_g; ret_e_q <= o_e;
                end
            end
            if (ret_active_q) begin
                ret_cnt_q <= ret_cnt_q + 3'd1;
                if (ret_cnt_q + 3'd1 == ret_len_c)
                    ret_active_q <= 1'b0;
            end

            // ---- Interior and right border ----
            // Send 12x12 luma and two 6x6 chroma interiors. At the end of a macroblock row
            // also send the right strip above the saved bottom rows.
            mem_rsp_valid_q <= mem_read_c;
            if (mem_read_c) begin
                mem_rsp_right_q <= mem_right_q;
                mem_rsp_plane_q <= mem_plane_q;
                mem_rsp_row_q <= mem_row_q;
                mem_rsp_word_q <= mem_word_q;
                if (!mem_right_q
                    && ((mem_plane_q == PLANE_Y && mem_word_q < 2'd2)
                        || (mem_plane_q != PLANE_Y && mem_word_q == 2'd0))) begin
                    mem_word_q <= mem_word_q + 2'd1;
                end else if (mem_row_q < ((mem_plane_q == PLANE_Y)
                                          ? 4'd11 : 4'd5)) begin
                    mem_row_q <= mem_row_q + 4'd1;
                    mem_word_q <= 2'd0;
                end else if (mem_plane_q != PLANE_CR) begin
                    mem_plane_q <= mem_plane_q + 2'd1;
                    mem_row_q <= 4'd0; mem_word_q <= 2'd0;
                end else if (!mem_right_q
                             && mb_x_q == MB_X_W'(W_MBS - 1)) begin
                    mem_right_q <= 1'b1; mem_plane_q <= PLANE_Y;
                    mem_row_q <= 4'd0; mem_word_q <= 2'd0;
                end else begin
                    mem_done_q <= 1'b1;
                end
            end

            // ---- Bottom border ----
            // Assemble four consecutive columns into one output row word.
            if (ctx_pending_q && state_q == S_FLUSH_LOAD) begin
                if (flush_plane_q == PLANE_Y)
                    flush_word_q <= replace_byte(
                        flush_word_q, ctx_tag_q[1:0],
                        word_byte(ctx_y_rdata, flush_row_q));
                else if (flush_plane_q == PLANE_CB)
                    flush_word_q <= replace_byte(
                        flush_word_q, ctx_tag_q[1:0],
                        flush_row_q[0] ? ctx_cb_rdata[7:0]
                                       : ctx_cb_rdata[15:8]);
                else
                    flush_word_q <= replace_byte(
                        flush_word_q, ctx_tag_q[1:0],
                        flush_row_q[0] ? ctx_cr_rdata[7:0]
                                       : ctx_cr_rdata[15:8]);
                ctx_rsp_q <= ctx_rsp_q + 3'd1;
            end

            // ---- Pass transitions ----
            // Finish all writes to the slot before readout. Release it after the last read returns.
            case (state_q)
                S_IDLE: begin
                    if (work_valid) begin
                        mb_x_q <= work_mb_x; mb_y_q <= work_mb_y;
                        qpy_q <= work_effective_qpy;
                        mb_inter_q <= work_inter;
                        unfiltered_top_q <= work_unfiltered_top;
                        mb_mv_x_q <= work_mv_l0_x;
                        mb_mv_y_q <= work_mv_l0_y;
                        mb_luma_nz_q <= work_luma_nz_4x4;
                        above_inter_q <= inter_row_mem_q[work_mb_x];
                        above_qp_q <= 6'd0;
                        state_q <= (work_mb_y != '0) ? S_TOP_QP : S_V_SETUP;
                    end
                end

                S_TOP_QP: begin
                    above_qp_q <= ctx_qp_rdata;
                    state_q <= S_V_SETUP;
                end

                S_V_SETUP: begin
                    ld_plane_q <= PLANE_Y; ld_b_q <= 1'b0; ld_p_q <= 1'b0;
                    ld_e_q <= v_first_e; ld_r_q <= 3'd0; ld_done_q <= 1'b0;
                    ld_cnt_q <= 7'd0; ld_req_cnt_q <= 7'd0;
                    nx_plane_q <= PLANE_Y; nx_b_q <= 1'b0;
                    nx_e_q <= v_first_e; nx_r_q <= 3'd0; nx_done_q <= 1'b0;
                    is_cnt_q <= 7'd0; out_cnt_q <= 7'd0;
                    defer_head_q <= 1'b0;
                    state_q <= S_V_RUN;
                end

                S_V_RUN: begin
                    if (ld_done_q && nx_done_q && !is_valid_q
                        && out_cnt_q == is_cnt_q && !load_pending_q
                        && defer_active_q == 2'b00 && !patch_active_q)
                        state_q <= S_H_SETUP;
                end

                S_H_SETUP: begin
                    h_cur_plane_q <= PLANE_Y; h_cur_g_q <= 2'd0;
                    h_cur_e_q <= h_first_e; h_c_q <= 2'd0;
                    h_done_q <= 1'b0; h_loaded_q <= 1'b0;
                    h_in_total_q <= 7'd0; h_out_total_q <= 7'd0;
                    h_ld_active_q <= 1'b1;
                    h_ld_plane_q <= PLANE_Y; h_ld_g_q <= 2'd0;
                    h_ld_e_q <= h_first_e;
                    h_ld_n_q <= h_first_c ? 4'd8 : 4'd4;
                    h_ld_cnt_q <= 4'd0; h_ld_rsp_q <= 4'd0;
                    ctx_req_q <= 3'd0; ctx_rsp_q <= 3'd0;
                    state_q <= S_H_RUN;
                end

                S_H_RUN: begin
                    if (h_done_q && !is_valid_q
                        && h_out_total_q == h_in_total_q && !ret_active_q) begin
                        mem_right_q <= 1'b0; mem_plane_q <= PLANE_Y;
                        mem_row_q <= 4'd0; mem_word_q <= 2'd0;
                        mem_done_q <= 1'b0;
                        state_q <= S_MEM_WALK;
                    end
                end

                S_MEM_WALK: begin
                    if (mem_done_q)
                        state_q <= S_QP_RELEASE;
                end

                S_QP_RELEASE: begin
                    left_qp_q <= qpy_q;
                    left_inter_q <= mb_inter_q;
                    left_mv_x_q <= mb_mv_x_q;
                    left_mv_y_q <= mb_mv_y_q;
                    left_nz_right_q <= {
                        mb_luma_nz_q[15], mb_luma_nz_q[11],
                        mb_luma_nz_q[7], mb_luma_nz_q[3]};
                    inter_row_mem_q[mb_x_q] <= mb_inter_q;
                    if ((mb_x_q == MB_X_W'(W_MBS - 1))
                        && (mb_y_q == MB_Y_W'(H_MBS - 1))) begin
                        flush_plane_q <= PLANE_Y; flush_row_q <= 2'd0;
                        flush_group_q <= 9'd0; state_q <= S_FLUSH_SETUP;
                    end else begin
                        state_q <= S_IDLE;
                    end
                end

                S_FLUSH_SETUP: begin
                    flush_word_q <= 32'd0;
                    ctx_req_q <= 3'd0; ctx_rsp_q <= 3'd0;
                    state_q <= S_FLUSH_LOAD;
                end

                S_FLUSH_LOAD: begin
                    if (ctx_rsp_q == 3'd4)
                        state_q <= S_FLUSH_EMIT;
                end

                S_FLUSH_EMIT: begin
                    if (flush_push_c) begin
                        if (flush_group_q + 9'd1 <
                            ((flush_plane_q == PLANE_Y) ? 9'(4 * W_MBS)
                                                       : 9'(2 * W_MBS))) begin
                            flush_group_q <= flush_group_q + 9'd1;
                            state_q <= S_FLUSH_SETUP;
                        end else if ((flush_plane_q == PLANE_Y
                                      && flush_row_q < 2'd3)
                                     || (flush_plane_q != PLANE_Y
                                         && flush_row_q < 2'd1)) begin
                            flush_group_q <= 9'd0;
                            flush_row_q <= flush_row_q + 2'd1;
                            state_q <= S_FLUSH_SETUP;
                        end else if (flush_plane_q != PLANE_CR) begin
                            flush_plane_q <= flush_plane_q + 2'd1;
                            flush_row_q <= 2'd0; flush_group_q <= 9'd0;
                            state_q <= S_FLUSH_SETUP;
                        end else begin
                            state_q <= S_IDLE;
                        end
                    end
                end

                default: begin
                    controller_fault <= 1'b1; state_q <= S_IDLE;
                end
            endcase
        end
    end
endmodule

`default_nettype wire
