// Copyright 2026 Mark Gajevskis
// SPDX-License-Identifier: Apache-2.0

// The residual pipeline converts source and prediction rows into quantised levels and reconstructed samples.
// Pulse mb_start while idle. Reset this sequencer, xform_rc and quant_lanes together. Tags select
// the next operation one clock before each result so the shared units need no arbitration.
//
// Subtract prediction, transform and quantise each 4x4 block. With the first input row at c,
// levels appear at c+11 through c+14. I4x4 luma feeds these straight back for inverse scaling
// and transformation. Reconstruction follows at c+22 through c+25 so later predictions can use it.
//
// Other blocks make separate forward and inverse passes, starting a block every eight clocks.
// Between passes, transform and scale the DC values of I16 luma and both chroma planes separately.
// The inverse pass reads levels, restores DC and adds the inverse residual to the saved prediction.
// For P16x16, hold drop_luma stable during the inverse pass. Each bit replaces the levels
// of one 8x8 quadrant with zeros in coding order. The level bank retains the forward results.
// A first level read at v gives reconstructed rows at v+12 through v+15.
// Only I4x4 prediction requests and admission to reconstruction can wait. Without waits,
// the earliest next mb_start is 408 clocks later for P16x16, 426 for I16 and 633 for I4x4.
`default_nettype none

module resid_stream
    import block_mapping_pkg::*;
(
    input  wire         clk,
    input  wire         rst,

    // Capture the macroblock class and both QPs together.
    input  wire         mb_start,
    input  wire  [1:0]  mb_class,        // 0 I16, 1 I4x4 (INXN below), 2 P16x16
    input  wire  [5:0]  qp_y,
    input  wire  [5:0]  qp_c,
    input  wire  [3:0]  drop_luma,

    // Hold i4_req and fwd_blk until acceptance. fwd_req follows three clocks later.
    output logic        i4_req,
    input  wire         eval_regen_accepted,

    // After fwd_req, assert row_valid for the next four clocks with the rows of fwd_blk.
    // The leftmost sample occupies bits 7..0 in both words. fwd_blk counts as in the standard,
    // 0..15 Y, 16..19 Cb, 20..23 Cr, but I4x4 luma visits its blocks in I4_VISIT_ORDER.
    output logic        fwd_req,
    output logic [4:0]  fwd_blk,
    input  wire         row_valid,
    input  wire  [31:0] src_row,
    input  wire  [31:0] pred_row,

    // Identify each forward result on l_dout so the caller can count non-zero levels.
    output logic        lvl_valid,
    output logic [2:0]  lvl_kind,  // 0 regular block, 1 I4x4 luma, 2 luma DC, 3 chroma DC
    output logic [4:0]  lvl_blk,  // For chroma DC, bit 0 selects the plane.

    // Reserve room before mb_start for I4x4. Other classes sample recon_ready at chroma DC tick 13.
    // Once admitted, keep recon_ready high for all 96 rows. There is no per-row stall.
    input  wire         recon_ready,
    output logic        recon_valid,
    output logic [4:0]  recon_blk,
    output logic [1:0]  recon_row,
    output logic [31:0] recon_pixels,

    // xform_rc. Routing decisions use the early tag and row index.
    output logic               u_in_valid,
    output logic               u_in_single,
    output logic [1:0]         u_in_mode,
    output logic [1:0]         u_in_post,
    output logic [7:0]         u_in_tag,
    output logic signed [17:0] u_in_row [4],
    input  wire                u_pre_valid,
    input  wire  [1:0]         u_pre_idx,
    input  wire  [7:0]         u_pre_tag,
    input  wire                u_valid,
    input  wire  [1:0]         u_idx,
    input  wire  [7:0]         u_tag,
    input  wire signed  [17:0] u_row [4],

    // quant_lanes. The tag pipeline runs here beside the four-cycle lanes.
    output logic [5:0]         l_in_qp,
    output logic               l_in_valid,
    output logic               l_in_iquant,
    output logic               l_in_dcmode,
    output logic               l_in_intra,
    output logic [1:0]         l_in_dciq,
    output logic [1:0]         l_in_cls [4],
    output logic signed [17:0] l_in [4],
    input  wire                l_valid,
    input  wire signed  [17:0] l_dout [4],

    // Port A reads take one clock. The caller switches banks only between accesses.
    /* verilator lint_off UNUSEDSIGNAL */
    input  wire                handoff_fire,
    /* verilator lint_on UNUSEDSIGNAL */
    output logic               ql_we,
    output logic [3:0]         ql_lane_we,
    output logic [6:0]         ql_row [4],
    output logic signed [15:0] ql_wdata [4],
    output logic               ql_rd,
    input  wire signed  [15:0] ql_rdata [4]
);
    localparam logic [1:0] CLS_I16 = 2'd0, CLS_INXN = 2'd1, CLS_P16 = 2'd2;

    // Transform tags identify the operation and block. Quantiser tags also carry the row.
    localparam logic [2:0] UK_FWD = 3'd0, UK_I4F = 3'd1, UK_LDCF = 3'd2, UK_CDCF = 3'd3,
                           UK_INV = 3'd4, UK_LDCI = 3'd6, UK_CDCI = 3'd7;
    localparam logic [2:0] LK_Q = 3'd0, LK_QI4 = 3'd1, LK_QLDC = 3'd2, LK_QCDC = 3'd3,
                           LK_IQ = 3'd4, LK_ILDC = 3'd6, LK_ICDC = 3'd7;

    localparam logic [1:0] M_FDCT = 2'd0, M_IDCT = 2'd1, M_FHT = 2'd2, M_IHT = 2'd3;

    // A horizontal Hadamard on (d0, d2, d3, d1) gives the 2x2 chroma DC transform in
    // raster order. The inverse takes raster order and returns the same lane permutation.
    localparam logic [1:0] CDC_LANE [4] = '{2'd0, 2'd3, 2'd1, 2'd2};

    typedef enum logic [2:0] {PH_IDLE, PH_I4, PH_GAP, PH_FWD, PH_DCL, PH_DCC, PH_INV, PH_TAIL} ph_t;
    ph_t        ph_q;
    logic [1:0] cls_q;
    logic [5:0] qpy_q, qpc_q, qpc6_q;  // QPc + 6 selects the inverse chroma DC scale.
    logic [4:0] step_q, tick_q;

    wire [4:0] seq_blk = (ph_q == PH_I4) ? {1'b0, I4_VISIT_ORDER[step_q[3:0]]} : step_q;

    function automatic logic has_dc(input logic [1:0] cls, input logic chroma);
        has_dc = chroma || (cls == CLS_I16);
    endfunction
    function automatic logic [2:0] dc_row_of(input logic [4:0] blk);
        dc_row_of = blk[4] ? {2'b10, blk[2]} : {1'b0, LUMA_SPEC_TO_RASTER[blk[3:0]][3:2]};
    endfunction
    function automatic logic [1:0] dc_lane_of(input logic [4:0] blk);
        dc_lane_of = blk[4] ? CDC_LANE[blk[1:0]] : LUMA_SPEC_TO_RASTER[blk[3:0]][1:0];
    endfunction
    function automatic logic [1:0] pos_cls(input logic [1:0] row, input logic [1:0] lane);
        pos_cls = QLEVEL_POS_CLASS[{row, lane}];
    endfunction

    // ---- Macroblock schedule ----
    // Each I4x4 luma block takes 30 clocks from acceptance. After a one-clock gap the ordinary
    // passes start at block 16. I16 and P16x16 start both passes at block 0.
    always_ff @(posedge clk) begin
        if (rst) begin
            ph_q   <= PH_IDLE;
            tick_q <= 5'd0;
            step_q <= 5'd0;
        end else begin
            tick_q <= tick_q + 5'd1;
            unique case (ph_q)
                PH_IDLE: begin
                    tick_q <= 5'd0;
                    step_q <= 5'd0;
                    if (mb_start) begin
                        cls_q <= mb_class;
                        qpy_q <= qp_y;
                        qpc_q <= qp_c;
                        qpc6_q <= qp_c + 6'd6;
                        ph_q  <= (mb_class == CLS_INXN) ? PH_I4 : PH_FWD;
                    end
                end
                PH_I4: if (i4_req && !eval_regen_accepted) begin
                    tick_q <= 5'd0;
                end else if (tick_q == 5'd29) begin
                    tick_q <= 5'd0;
                    step_q <= step_q + 5'd1;
                    if (step_q == 5'd15) ph_q <= PH_GAP;
                end
                PH_GAP: begin
                    tick_q <= 5'd0;
                    ph_q   <= PH_FWD;
                end
                PH_FWD: if (tick_q == 5'd7) begin
                    tick_q <= 5'd0;
                    step_q <= step_q + 5'd1;
                    if (step_q == 5'd23) ph_q <= (cls_q == CLS_I16) ? PH_DCL : PH_DCC;
                end
                PH_DCL: if (tick_q == 5'd17) begin
                    tick_q <= 5'd0;
                    ph_q   <= PH_DCC;
                end
                PH_DCC: if (tick_q == 5'd13) begin
                    tick_q <= 5'd13;
                    if ((cls_q == CLS_INXN) || recon_ready) begin
                        tick_q <= 5'd0;
                        step_q <= (cls_q == CLS_INXN) ? 5'd16 : 5'd0;
                        ph_q   <= PH_INV;
                    end
                end
                PH_INV: if (tick_q == 5'd7) begin
                    tick_q <= 5'd0;
                    step_q <= step_q + 5'd1;
                    if (step_q == 5'd23) ph_q <= PH_TAIL;
                end
                PH_TAIL: if (tick_q == 5'd8) begin
                    ph_q      <= PH_IDLE;
                end
                default: ph_q <= PH_IDLE;
            endcase
        end
    end

    // ---- Requests ----
    // Read each DC row a clock before the Hadamard input. For reconstruction, fetch DC
    // on the fourth level read and hold it until the first inverse transform row.
    assign i4_req  = !rst && (ph_q == PH_I4) && (tick_q == 5'd0);
    assign fwd_req = !rst && (((ph_q == PH_FWD) && (tick_q == 5'd0)) ||
                              ((ph_q == PH_I4) && (tick_q == 5'd3)));
    assign fwd_blk = seq_blk;

    wire       dc_rd_seq   = ((ph_q == PH_DCL) && (tick_q >= 5'd1) && (tick_q <= 5'd4)) ||
                             ((ph_q == PH_DCC) && ((tick_q == 5'd1) || (tick_q == 5'd3)));
    wire       dc_rd_luma  = (ph_q == PH_DCL);
    wire [2:0] dc_rd_seq_row = dc_rd_luma ? {1'b0, tick_q[1:0] - 2'd1} : {2'b10, tick_q[1]};
    wire       dc_rd_merge = (ph_q == PH_INV) && has_dc(cls_q, step_q[4]) && (tick_q == 5'd3);
    assign     ql_rd       = !rst && (ph_q == PH_INV) && (tick_q <= 5'd3);

    // ---- Forward rows ----
    // Subtract in nine bits and retain each prediction for the inverse pass.
    logic [4:0] fwd_blk_q;
    logic [2:0] fwd_kind_q;
    logic [1:0] rin_cnt_q;
    logic signed [8:0] resid_q [4];

    always_ff @(posedge clk) begin
        if (rst)            rin_cnt_q <= 2'd0;
        else if (row_valid) rin_cnt_q <= rin_cnt_q + 2'd1;
    end
    always_ff @(posedge clk) begin
        if (fwd_req) begin
            fwd_blk_q  <= fwd_blk;
            fwd_kind_q <= (ph_q == PH_I4) ? UK_I4F : UK_FWD;
        end
        for (int l = 0; l < 4; l++)
            resid_q[l] <= $signed({1'b0, src_row[8*l +: 8]}) - $signed({1'b0, pred_row[8*l +: 8]});
    end

    // Blocks 0..15 hold luma, 16..19 Cb and 20..23 Cr. The low address bits select the row.
    (* ram_style = "block" *) logic [31:0] pred_mem [0:95];
    always_ff @(posedge clk) begin
        if (!rst && row_valid)
            pred_mem[{fwd_blk_q, rin_cnt_q}] <= pred_row;
    end

    // ---- Pipeline tags ----
    // The transform returns its tag. Delay the quantiser tag locally to match the four lanes.
    wire  [2:0]         u_kind = u_tag[7:5];
    wire  [4:0]         u_blk  = u_tag[4:0];

    assign l_in_intra = cls_q != CLS_P16;
    logic [9:0]         l_in_tag;
    logic [9:0]         l_tag_d [4];
    logic [2:0]         l_v_d;
    wire  [2:0]         l_kind = l_tag_d[3][9:7];
    wire  [4:0]         l_blk  = l_tag_d[3][6:2];
    // One clock before a beat leaves the lanes.
    wire                lp_valid = l_v_d[2];
    wire  [2:0]         lp_kind  = l_tag_d[2][9:7];
    wire  [4:0]         lp_blk   = l_tag_d[2][6:2];
    wire  [1:0]         lp_row   = l_tag_d[2][1:0];

    always_ff @(posedge clk) begin
        l_tag_d[0] <= l_in_tag;
        for (int i = 1; i < 4; i++) l_tag_d[i] <= l_tag_d[i-1];
        if (rst) l_v_d <= 3'd0;
        else     l_v_d <= {l_v_d[1:0], l_in_valid};
    end

    // ---- DC storage ----
    // Luma occupies rows 0..3 in raster order. Cb and Cr use rows 4 and 5 in CDC_LANE order.
    // Reconstructed rows replace the forward values after the inverse Hadamard and scaling.
    (* ram_style = "distributed" *) logic signed [17:0] dc_mem0 [8];
    (* ram_style = "distributed" *) logic signed [17:0] dc_mem1 [8];
    (* ram_style = "distributed" *) logic signed [17:0] dc_mem2 [8];
    (* ram_style = "distributed" *) logic signed [17:0] dc_mem3 [8];
    logic signed [17:0] dc_rd_q [4];

    // Prepare one write enable for a forward DC value or all four for a reconstructed row.
    logic       cap_q;
    logic [2:0] dc_waddr_q;
    logic [3:0] dc_we_q;
    wire        cap_pre   = u_pre_valid && (u_pre_tag[7:5] == UK_FWD) && (u_pre_idx == 2'd0) &&
                            has_dc(cls_q, u_pre_tag[4]);
    wire        dcrow_pre = lp_valid && ((lp_kind == LK_ILDC) || (lp_kind == LK_ICDC));
    always_ff @(posedge clk) begin
        if (rst) begin
            cap_q   <= 1'b0;
            dc_we_q <= 4'd0;
        end else begin
            cap_q   <= cap_pre;
            dc_we_q <= cap_pre ? (4'b0001 << dc_lane_of(u_pre_tag[4:0])) : {4{dcrow_pre}};
        end
        dc_waddr_q <= cap_pre ? dc_row_of(u_pre_tag[4:0])
                              : ((lp_kind == LK_ILDC) ? {1'b0, lp_row} : {2'b10, lp_blk[0]});
    end
    wire [3:0]  dc_we     = rst ? 4'd0 : dc_we_q;
    wire [2:0]  dc_raddr  = dc_rd_seq ? dc_rd_seq_row : dc_row_of(step_q);

    always_ff @(posedge clk) begin
        if (dc_we[0]) dc_mem0[dc_waddr_q] <= cap_q ? u_row[0] : l_dout[0];
        if (dc_we[1]) dc_mem1[dc_waddr_q] <= cap_q ? u_row[0] : l_dout[1];
        if (dc_we[2]) dc_mem2[dc_waddr_q] <= cap_q ? u_row[0] : l_dout[2];
        if (dc_we[3]) dc_mem3[dc_waddr_q] <= cap_q ? u_row[0] : l_dout[3];
        if (!rst && (dc_rd_seq || dc_rd_merge)) begin
            dc_rd_q[0] <= dc_mem0[dc_raddr];
            dc_rd_q[1] <= dc_mem1[dc_raddr];
            dc_rd_q[2] <= dc_mem2[dc_raddr];
            dc_rd_q[3] <= dc_mem3[dc_raddr];
        end
    end

    // ---- Transform input ----
    // Select residuals, collected DC or quantiser results. On inverse row zero, insert the
    // separately scaled DC value in lane zero before the horizontal pass.
    localparam logic [1:0] US_RESID = 2'd0, US_DC = 2'd1, US_LANES = 2'd2;
    logic       ui_valid_q, ui_single_q, ui_merge_q;
    logic [1:0] ui_src_q, ui_mode_q, ui_post_q, ui_mlane_q;
    logic [7:0] ui_tag_q;
    wire lp_to_unit = lp_valid && ((lp_kind == LK_QLDC) || (lp_kind == LK_QCDC) || (lp_kind == LK_IQ));

    always_ff @(posedge clk) begin
        if (rst) ui_valid_q <= 1'b0;
        else     ui_valid_q <= row_valid || dc_rd_seq || lp_to_unit;
        if (row_valid) begin
            ui_src_q    <= US_RESID;
            ui_single_q <= 1'b0;
            ui_mode_q   <= M_FDCT;
            ui_post_q   <= 2'd0;
            ui_tag_q    <= {fwd_kind_q, fwd_blk_q};
            ui_merge_q  <= 1'b0;
        end else if (dc_rd_seq) begin
            ui_src_q    <= US_DC;
            ui_single_q <= !dc_rd_luma;
            ui_mode_q   <= M_FHT;
            ui_post_q   <= dc_rd_luma ? 2'd1 : 2'd0;
            ui_tag_q    <= dc_rd_luma ? {UK_LDCF, 5'd0} : {UK_CDCF, 4'd0, tick_q[1]};
            ui_merge_q  <= 1'b0;
        end else begin
            ui_src_q    <= US_LANES;
            ui_single_q <= (lp_kind == LK_QCDC);
            ui_mode_q   <= (lp_kind == LK_IQ) ? M_IDCT : M_IHT;
            ui_post_q   <= (lp_kind == LK_IQ) ? 2'd2 : 2'd0;
            ui_tag_q    <= (lp_kind == LK_IQ)   ? {UK_INV, lp_blk} :
                           (lp_kind == LK_QLDC) ? {UK_LDCI, 5'd0} : {UK_CDCI, lp_blk};
            ui_merge_q  <= (lp_kind == LK_IQ) && (lp_row == 2'd0) && has_dc(cls_q, lp_blk[4]);
        end
        ui_mlane_q <= dc_lane_of(lp_blk);
    end

    always_comb begin
        u_in_valid  = ui_valid_q;
        u_in_single = ui_single_q;
        u_in_mode   = ui_mode_q;
        u_in_post   = ui_post_q;
        u_in_tag    = ui_tag_q;
        for (int l = 0; l < 4; l++) begin
            unique case (ui_src_q)
                US_RESID: u_in_row[l] = {{9{resid_q[l][8]}}, resid_q[l]};
                US_DC:    u_in_row[l] = dc_rd_q[l];
                default:  u_in_row[l] = l_dout[l];
            endcase
        end
        if (ui_merge_q)
            u_in_row[0] = dc_rd_q[ui_mlane_q];
    end

    // ---- Level memory ----
    // Luma blocks occupy four aligned rows in raster order. Each chroma block stores only
    // positions 1..15, so position p in chroma block k has index 255 + 15*k + p.
    function automatic logic [6:0] ac_addr(input logic [4:0] blk, input logic [1:0] row, input logic [1:0] s);
        logic [2:0] kk;
        logic [1:0] lane;
        // The low two bits of the canonical index are the known slice s.
        logic [1:0] unused_slice;
        logic [6:0] chroma_row;
        begin
            kk   = blk[2:0];
            lane = s + 2'd1 + kk[1:0];
            {chroma_row, unused_slice} = 9'd255 + 9'd15 * {6'd0, kk} + {5'd0, row, lane};
            ac_addr = blk[4] ? chroma_row : {1'b0, LUMA_SPEC_TO_RASTER[blk[3:0]], row};
        end
    endfunction

    // Prepare per-lane addresses and enables one clock before the write.
    logic       lo_level_q;
    logic [3:0] lo_lwe_q;
    logic [1:0] lo_rot_q;
    logic [6:0] lo_row_q [4];
    wire        lp_is_level = lp_valid && !lp_kind[2];
    always_ff @(posedge clk) begin
        if (rst) lo_level_q <= 1'b0;
        else     lo_level_q <= lp_is_level;
        lo_rot_q <= ((lp_kind == LK_Q) || (lp_kind == LK_QI4)) && lp_blk[4] ? (2'd1 + lp_blk[1:0]) : 2'd0;
        for (int s = 0; s < 4; s++) begin
            unique case (lp_kind)
                LK_QLDC: begin
                    lo_row_q[s] <= 7'd94 + {5'd0, lp_row};
                    lo_lwe_q[s] <= 1'b1;
                end
                LK_QCDC: begin
                    lo_row_q[s] <= 7'd98 + {6'd0, lp_blk[0]};
                    lo_lwe_q[s] <= 1'b1;
                end
                default: begin
                    lo_row_q[s] <= ac_addr(lp_blk, lp_row, s[1:0]);
                    // Chroma position zero is absent, in slice (-1 - kk) mod 4.
                    lo_lwe_q[s] <= !(lp_blk[4] && (lp_row == 2'd0) && (s[1:0] == ~lp_blk[1:0]));
                end
            endcase
        end
    end
    always_comb begin
        ql_we      = !rst && lo_level_q;
        ql_lane_we = lo_lwe_q;
        for (int s = 0; s < 4; s++) begin
            logic [1:0] lane;
            lane = s[1:0] + lo_rot_q;
            ql_row[s]   = lo_level_q ? lo_row_q[s] : ac_addr(step_q, tick_q[1:0], s[1:0]);
            ql_wdata[s] = l_dout[lane][15:0];
        end
    end

    // ---- Quantiser input ----
    // The schedule selects one source per clock from the transform, I4x4 feedback and level memory.
    // Undo the chroma lane rotation on reads and zero the unused DC position.
    localparam logic [1:0] LS_UNIT = 2'd0, LS_FB = 2'd1, LS_READ = 2'd2, LS_ZERO = 2'd3;
    logic       li_valid_q, li_iquant_q, li_dcmode_q, li_zero0_q;
    logic [1:0] li_src_q, li_dciq_q, li_rot_q;
    logic [5:0] li_qp_q;
    logic [1:0] li_cls_q [4];
    logic [9:0] li_tag_q;
    wire  [2:0] up_kind = u_pre_tag[7:5];
    wire  [4:0] up_blk  = u_pre_tag[4:0];
    wire up_to_lanes = u_pre_valid && (up_kind != UK_INV);
    wire lp_fb_i4    = lp_valid && (lp_kind == LK_QI4);

    always_ff @(posedge clk) begin
        if (rst) li_valid_q <= 1'b0;
        else     li_valid_q <= up_to_lanes || lp_fb_i4 || ql_rd;
        li_iquant_q <= 1'b1;
        li_dcmode_q <= 1'b0;
        li_dciq_q   <= 2'd0;
        li_zero0_q  <= 1'b0;
        li_rot_q    <= 2'd0;
        for (int l = 0; l < 4; l++) li_cls_q[l] <= 2'd0;
        if (up_to_lanes) begin
            li_src_q <= LS_UNIT;
            li_qp_q  <= qpy_q;
            unique case (up_kind)
                UK_LDCF: begin
                    li_iquant_q <= 1'b0;
                    li_dcmode_q <= 1'b1;
                    li_tag_q    <= {LK_QLDC, 5'd0, u_pre_idx};
                end
                UK_CDCF: begin
                    li_iquant_q <= 1'b0;
                    li_dcmode_q <= 1'b1;
                    li_qp_q     <= qpc_q;
                    li_tag_q    <= {LK_QCDC, up_blk, 2'd0};
                end
                UK_LDCI: begin
                    li_dciq_q <= 2'd1;
                    li_tag_q  <= {LK_ILDC, 5'd0, u_pre_idx};
                end
                UK_CDCI: begin
                    li_dciq_q <= 2'd2;
                    li_qp_q   <= qpc6_q;
                    li_tag_q  <= {LK_ICDC, up_blk, 2'd0};
                end
                default: begin   // UK_FWD, UK_I4F
                    li_iquant_q <= 1'b0;
                    li_qp_q     <= up_blk[4] ? qpc_q : qpy_q;
                    li_tag_q    <= {(up_kind == UK_I4F) ? LK_QI4 : LK_Q, up_blk, u_pre_idx};
                    li_zero0_q  <= cap_pre;
                    for (int l = 0; l < 4; l++) li_cls_q[l] <= pos_cls(u_pre_idx, l[1:0]);
                end
            endcase
        end else if (lp_fb_i4) begin
            li_src_q <= LS_FB;
            li_qp_q  <= qpy_q;
            li_tag_q <= {LK_IQ, lp_blk, lp_row};
            for (int l = 0; l < 4; l++) li_cls_q[l] <= pos_cls(lp_row, l[1:0]);
        end else begin
            li_src_q   <= (cls_q == CLS_P16 && !step_q[4] && drop_luma[step_q[3:2]]) ? LS_ZERO : LS_READ;
            li_qp_q    <= step_q[4] ? qpc_q : qpy_q;
            li_tag_q   <= {LK_IQ, step_q, tick_q[1:0]};
            li_zero0_q <= step_q[4] && (tick_q[1:0] == 2'd0);
            li_rot_q   <= step_q[4] ? (2'd1 + step_q[1:0]) : 2'd0;
            for (int l = 0; l < 4; l++) li_cls_q[l] <= pos_cls(tick_q[1:0], l[1:0]);
        end
    end

    always_comb begin
        l_in_valid  = li_valid_q;
        l_in_iquant = li_iquant_q;
        l_in_dcmode = li_dcmode_q;
        l_in_dciq   = li_dciq_q;
        l_in_qp     = li_qp_q;
        l_in_tag    = li_tag_q;
        for (int l = 0; l < 4; l++) begin
            logic [1:0] s;
            s = l[1:0] - li_rot_q;
            l_in_cls[l] = li_cls_q[l];
            unique case (li_src_q)
                LS_UNIT: l_in[l] = u_row[l];
                LS_FB:   l_in[l] = l_dout[l];
                LS_READ: l_in[l] = {{2{ql_rdata[s][15]}}, ql_rdata[s]};
                default: l_in[l] = 18'sd0;
            endcase
        end
        if (li_zero0_q) l_in[0] = 18'sd0;
    end

    assign lvl_valid = lo_level_q && l_valid;
    assign lvl_kind  = l_kind;
    assign lvl_blk   = l_blk;

    // ---- Reconstruction ----
    // Start the prediction read on the early tag so the row arrives with the inverse residual.
    logic [31:0] pred_rd_q;
    wire         pred_rd = u_pre_valid && (up_kind == UK_INV);
    wire [6:0]   pred_raddr = {up_blk, u_pre_idx};
    always_ff @(posedge clk) begin
        if (pred_rd)
            pred_rd_q <= pred_mem[pred_raddr];
    end

    function automatic logic [7:0] clip_add(input logic [7:0] pred, input logic signed [17:0] resid);
        logic signed [19:0] sum;
        begin
            sum = $signed({12'd0, pred}) + {{2{resid[17]}}, resid};
            if (sum < 20'sd0)        clip_add = 8'd0;
            else if (sum > 20'sd255) clip_add = 8'd255;
            else                     clip_add = sum[7:0];
        end
    endfunction

    always_ff @(posedge clk) begin
        if (rst) recon_valid <= 1'b0;
        else     recon_valid <= u_valid && (u_kind == UK_INV);
        recon_blk <= u_blk;
        recon_row <= u_idx;
        for (int l = 0; l < 4; l++)
            recon_pixels[8*l +: 8] <= clip_add(pred_rd_q[8*l +: 8], u_row[l]);
    end

`ifndef SYNTHESIS
    // Check exclusive access to shared units and storage, and room for every reconstructed row.
    always_ff @(posedge clk)
        if (!rst) begin
            if (!$onehot0({row_valid, dc_rd_seq, lp_to_unit}))
                $fatal(1, "resid_stream: multiple sources at the transform input");
            if (!$onehot0({up_to_lanes, lp_fb_i4, ql_rd}))
                $fatal(1, "resid_stream: multiple sources at the quantiser input");
            if (cap_pre && dcrow_pre)
                $fatal(1, "resid_stream: two writes to the DC store");
            if (ql_we && ql_rd)
                $fatal(1, "resid_stream: level write and level read in one clock");
            if (handoff_fire && (ql_rd || (ql_we && (|ql_lane_we))))
                $fatal(1, "resid_stream: level bank accessed on port A during handoff");
            if (recon_valid && !recon_ready)
                $fatal(1, "resid_stream: reconstruction row while recon_ready low");
        end
`endif
endmodule

`default_nettype wire
