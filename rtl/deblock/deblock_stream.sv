// Copyright 2026 Mark Gajevskis
// SPDX-License-Identifier: Apache-2.0

// Buffer reconstructed macroblocks and the previous row's bottom samples for deblocking.
// Two 384-byte slots let the tail fill one while the filter works on the other. Pulse
// frame_start before the first row. Supply macroblocks in raster order. Each needs 96
// valid/ready transfers, one per clock at most. A slot stays reserved from its first transfer
// through work_release. Capture can pause between rows without losing the reservation.
//
// Pulse recon_mb_done after the last transfer, with the coordinates and filter parameters.
// Each slot keeps the upper boundary flag with the picture coordinates.
// A completed slot joins the work queue on that edge. The oldest slot remains selected until
// released. All enabled memory reads return data one clock later.

`default_nettype none

module deblock_stream #(
    parameter int W_MBS = 80,
    parameter int H_MBS = 45,
    localparam int MB_X_W = ($clog2(W_MBS) > 1) ? $clog2(W_MBS) : 1,
    localparam int MB_Y_W = ($clog2(H_MBS) > 1) ? $clog2(H_MBS) : 1,
    localparam int Y_CTX_AW = ($clog2(16 * W_MBS) > 1) ?
                             $clog2(16 * W_MBS) : 1,
    localparam int C_CTX_AW = ($clog2(8 * W_MBS) > 1) ?
                             $clog2(8 * W_MBS) : 1,
    localparam int QP_CTX_AW = ($clog2(W_MBS) > 1) ? $clog2(W_MBS) : 1
) (
    input  wire                    clk,
    input  wire                    rst,
    input  wire                    frame_start,

    // Send each tag once as rows 0..3, without interleaving. Tags 0..15 are luma, 16..19 Cb
    // and 20..23 Cr in the block order of the standard. Bits 31..24 hold the leftmost sample.
    input  wire                    recon_valid,
    output logic                   recon_ready,
    input  wire [31:0]             recon_pixels,
    input  wire [4:0]              recon_tag,
    input  wire [1:0]              recon_row,
    // Completion is separate from row transfers. recon_inter is low for an intra macroblock.
    input  wire                    recon_mb_done,
    input  wire [MB_X_W-1:0]       recon_mb_x,
    input  wire [MB_Y_W-1:0]       recon_mb_y,
    input  wire [5:0]              recon_effective_qpy,
    input  wire                    recon_inter,
    input  wire                    recon_unfiltered_top,
    input  wire signed [15:0]      recon_mv_l0_x,
    input  wire signed [15:0]      recon_mv_l0_y,
    input  wire [15:0]             recon_luma_nz_4x4,

    // Pulse work_release with work_valid when the filter has finished using the slot.
    output logic                   work_valid,
    input  wire                    work_release,
    output logic [MB_X_W-1:0]      work_mb_x,
    output logic [MB_Y_W-1:0]      work_mb_y,
    output logic [5:0]             work_effective_qpy,
    output logic                   work_inter,
    output logic                   work_unfiltered_top,
    output logic signed [15:0]     work_mv_l0_x,
    output logic signed [15:0]     work_mv_l0_y,
    output logic [15:0]            work_luma_nz_4x4,

    // Addresses count four-pixel words in raster order within each plane.
    // Plane 0 has 64 luma words. Planes 1 and 2 have 16 words each for Cb and Cr.
    input  wire                    work_rd_en,
    input  wire [1:0]              work_rd_plane,
    input  wire [5:0]              work_rd_addr,
    output logic [31:0]            work_rd_data,
    // The filter may read and write different words on the same edge.
    input  wire                    work_wr_en,
    input  wire [1:0]              work_wr_plane,
    input  wire [5:0]              work_wr_addr,
    input  wire [31:0]             work_wr_data,

    // Index bottom samples by horizontal sample coordinate. Luma holds rows 12..15.
    input  wire                    ctx_y_re,
    input  wire [Y_CTX_AW-1:0]     ctx_y_raddr,
    output logic [31:0]            ctx_y_rdata,
    input  wire                    ctx_y_we,
    input  wire [Y_CTX_AW-1:0]     ctx_y_waddr,
    input  wire [31:0]             ctx_y_wdata,

    // Each chroma plane holds rows 6 and 7.
    input  wire                    ctx_cb_re,
    input  wire [C_CTX_AW-1:0]     ctx_cb_raddr,
    output logic [15:0]            ctx_cb_rdata,
    input  wire                    ctx_cb_we,
    input  wire [C_CTX_AW-1:0]     ctx_cb_waddr,
    input  wire [15:0]             ctx_cb_wdata,

    input  wire                    ctx_cr_re,
    input  wire [C_CTX_AW-1:0]     ctx_cr_raddr,
    output logic [15:0]            ctx_cr_rdata,
    input  wire                    ctx_cr_we,
    input  wire [C_CTX_AW-1:0]     ctx_cr_waddr,
    input  wire [15:0]             ctx_cr_wdata,

    // One luma QP per macroblock column.
    input  wire                    ctx_qp_re,
    input  wire [QP_CTX_AW-1:0]    ctx_qp_raddr,
    output logic [5:0]             ctx_qp_rdata,
    input  wire                    ctx_qp_we,
    input  wire [QP_CTX_AW-1:0]    ctx_qp_waddr,
    input  wire [5:0]              ctx_qp_wdata,

    // Capture or queue errors remain flagged until reset or frame_start.
    output logic                   capture_fault
);

    import block_mapping_pkg::*;

    // ---- Slot layout ----
    // Each bank has one write port and one synchronous read port. Words 0..63 hold luma,
    // 64..79 hold Cb and 80..95 hold Cr.
    (* ram_style = "block" *) logic [31:0] slot0_mem_q [0:95];
    (* ram_style = "block" *) logic [31:0] slot1_mem_q [0:95];

    logic [MB_X_W-1:0]   slot_mb_x_q [0:1];
    logic [MB_Y_W-1:0]   slot_mb_y_q [0:1];
    logic [5:0]          slot_effective_qpy_q [0:1];
    logic                slot_inter_q [0:1];
    logic                slot_unfiltered_top_q [0:1];
    logic signed [15:0] slot_mv_l0_x_q [0:1];
    logic signed [15:0] slot_mv_l0_y_q [0:1];
    logic [15:0]         slot_luma_nz_q [0:1];

    // The bottom samples occupy six bytes per luma column, independent of picture height.
    logic [31:0] y_bottom_mem_q  [0:16*W_MBS-1];
    logic [15:0] cb_bottom_mem_q [0:8*W_MBS-1];
    logic [15:0] cr_bottom_mem_q [0:8*W_MBS-1];
    logic [5:0]  qp_row_mem_q    [0:W_MBS-1];

    logic [1:0] slot_busy_q;
    logic       cap_active_q;
    logic       cap_slot_q;
    logic [6:0] cap_beats_q;
    // A bit per tag detects repeated blocks. The low beat count and current tag check row order.
    logic [23:0] cap_tag_seen_q;
    logic [4:0] cap_group_tag_q;

    logic [1:0] queue_count_q;
    logic       queue_slot0_q;
    logic       queue_slot1_q;

    logic free_available_c;
    logic free_slot_c;
    logic cap_fire_c;
    logic cap_write_slot_c;
    logic cap_tag_valid_c;
    logic [6:0] cap_word_addr_c;
    logic cap_order_valid_c;
    logic [3:0] cap_bibj_c;
    logic enqueue_c;
    logic release_c;
    logic [6:0] work_rd_word_addr_c;
    logic [6:0] work_wr_word_addr_c;

    // ---- Capture and addressing ----
    // Accept the first beat only with a free slot. After beat 96 wait for recon_mb_done.
    always_comb begin
        free_available_c = !slot_busy_q[0] || !slot_busy_q[1];
        free_slot_c = slot_busy_q[0]; // choose slot 0 when free, else slot 1
        recon_ready = !rst && !frame_start &&
                      (cap_active_q ? (cap_beats_q < 7'd96)
                                    : free_available_c);
        cap_fire_c = recon_valid && recon_ready;
        cap_write_slot_c = cap_active_q ? cap_slot_q : free_slot_c;
        cap_tag_valid_c = recon_tag < 5'd24;
        cap_order_valid_c = 1'b0;
        if (cap_tag_valid_c) begin
            if (!cap_active_q) begin
                cap_order_valid_c = (recon_row == 2'd0);
            end else if (recon_row == 2'd0) begin
                cap_order_valid_c = (cap_beats_q[1:0] == 2'd0)
                                  && !cap_tag_seen_q[recon_tag];
            end else begin
                cap_order_valid_c = (recon_row == cap_beats_q[1:0])
                                  && (recon_tag == cap_group_tag_q);
            end
        end

        // Convert the input block tag to a spatial row and column within its plane.
        cap_word_addr_c = 7'd0;
        cap_bibj_c = 4'd0;
        if (recon_tag < 5'd16) begin
            cap_bibj_c = LUMA_SPEC_BI_BJ[recon_tag[3:0]];
            cap_word_addr_c = 7'(
                (int'(cap_bibj_c[3:2]) * 4 + int'(recon_row)) * 4
                + int'(cap_bibj_c[1:0]));
        end else if (recon_tag < 5'd20) begin
            cap_bibj_c = CHROMA_SPEC_BI_BJ[recon_tag[1:0]];
            cap_word_addr_c = 7'(64 +
                (int'(cap_bibj_c[3:2]) * 4 + int'(recon_row)) * 2
                + int'(cap_bibj_c[1:0]));
        end else if (recon_tag < 5'd24) begin
            cap_bibj_c = CHROMA_SPEC_BI_BJ[recon_tag[1:0]];
            cap_word_addr_c = 7'(80 +
                (int'(cap_bibj_c[3:2]) * 4 + int'(recon_row)) * 2
                + int'(cap_bibj_c[1:0]));
        end
        unique case (work_rd_plane)
            2'd0: work_rd_word_addr_c = 7'(work_rd_addr);
            2'd1: work_rd_word_addr_c = 7'(64 + int'(work_rd_addr[3:0]));
            2'd2: work_rd_word_addr_c = 7'(80 + int'(work_rd_addr[3:0]));
            default: work_rd_word_addr_c = 7'd0;
        endcase
        unique case (work_wr_plane)
            2'd0: work_wr_word_addr_c = 7'(work_wr_addr);
            2'd1: work_wr_word_addr_c = 7'(64 + int'(work_wr_addr[3:0]));
            2'd2: work_wr_word_addr_c = 7'(80 + int'(work_wr_addr[3:0]));
            default: work_wr_word_addr_c = 7'd0;
        endcase
        enqueue_c = recon_mb_done && cap_active_q &&
                    (cap_beats_q == 7'd96) && (&cap_tag_seen_q);
        release_c = work_release && work_valid;
    end

    assign work_valid = (queue_count_q != 2'd0);
    assign work_mb_x = slot_mb_x_q[queue_slot0_q];
    assign work_mb_y = slot_mb_y_q[queue_slot0_q];
    assign work_effective_qpy = slot_effective_qpy_q[queue_slot0_q];
    assign work_unfiltered_top = slot_unfiltered_top_q[queue_slot0_q];
    assign work_inter = slot_inter_q[queue_slot0_q];
    assign work_mv_l0_x = slot_mv_l0_x_q[queue_slot0_q];
    assign work_mv_l0_y = slot_mv_l0_y_q[queue_slot0_q];
    assign work_luma_nz_4x4 = slot_luma_nz_q[queue_slot0_q];

    // ---- Slot memory ports ----
    // Capture and filter writes can overlap because they target different banks.
    wire        bank0_cap_c = cap_fire_c && cap_tag_valid_c && !cap_write_slot_c;
    wire        bank1_cap_c = cap_fire_c && cap_tag_valid_c && cap_write_slot_c;
    wire        bank0_we_c = bank0_cap_c || (work_wr_en && work_valid && !queue_slot0_q);
    wire        bank1_we_c = bank1_cap_c || (work_wr_en && work_valid && queue_slot0_q);
    wire [6:0]  bank0_wa_c = bank0_cap_c ? cap_word_addr_c : work_wr_word_addr_c;
    wire [6:0]  bank1_wa_c = bank1_cap_c ? cap_word_addr_c : work_wr_word_addr_c;
    wire [31:0] bank0_wd_c = bank0_cap_c ? recon_pixels : work_wr_data;
    wire [31:0] bank1_wd_c = bank1_cap_c ? recon_pixels : work_wr_data;

    always_ff @(posedge clk)
        if (bank0_we_c)
            slot0_mem_q[bank0_wa_c] <= bank0_wd_c;

    always_ff @(posedge clk)
        if (bank1_we_c)
            slot1_mem_q[bank1_wa_c] <= bank1_wd_c;

    // Delay the bank selector with the read so a queue change cannot redirect the response.
    logic [31:0] slot0_rd_q, slot1_rd_q;
    logic        rd_bank_q;
    wire         work_rd_c = work_rd_en && work_valid;

    always_ff @(posedge clk) begin
        if (rst)
            slot0_rd_q <= 32'd0;
        else if (work_rd_c && !queue_slot0_q)
            slot0_rd_q <= slot0_mem_q[work_rd_word_addr_c];
    end

    always_ff @(posedge clk) begin
        if (rst)
            slot1_rd_q <= 32'd0;
        else if (work_rd_c && queue_slot0_q)
            slot1_rd_q <= slot1_mem_q[work_rd_word_addr_c];
    end

    always_ff @(posedge clk) begin
        if (rst)
            rd_bank_q <= 1'b0;
        else if (work_rd_c)
            rd_bank_q <= queue_slot0_q;
    end

    assign work_rd_data = rd_bank_q ? slot1_rd_q : slot0_rd_q;

`ifndef SYNTHESIS
    // Check that neither slot reads and writes the same word in one clock.
    wire bank0_rd_chk_c = work_rd_c && !queue_slot0_q;
    wire bank1_rd_chk_c = work_rd_c && queue_slot0_q;
    always @(posedge clk) begin
        if (!rst) begin
            if (bank0_rd_chk_c && bank0_we_c && (bank0_wa_c == work_rd_word_addr_c))
                $fatal(1, "deblock_stream: word %0d of bank 0 read and written (%0s write) in one clock",
                       bank0_wa_c, bank0_cap_c ? "capture" : "work");
            if (bank1_rd_chk_c && bank1_we_c && (bank1_wa_c == work_rd_word_addr_c))
                $fatal(1, "deblock_stream: word %0d of bank 1 read and written (%0s write) in one clock",
                       bank1_wa_c, bank1_cap_c ? "capture" : "work");
        end
    end
`endif

    // ---- Completion queue ----
    // Queue slot numbers in completion order. Only release frees a slot for reuse.
    always_ff @(posedge clk) begin
        if (rst || frame_start) begin
            slot_busy_q <= 2'b00;
            cap_active_q <= 1'b0;
            cap_slot_q <= 1'b0;
            cap_beats_q <= 7'd0;
            cap_tag_seen_q <= '0;
            cap_group_tag_q <= 5'd0;
            queue_count_q <= 2'd0;
            queue_slot0_q <= 1'b0;
            queue_slot1_q <= 1'b0;
            capture_fault <= 1'b0;
        end else begin
            if (cap_fire_c) begin
                if (!cap_tag_valid_c || !cap_order_valid_c) begin
                    capture_fault <= 1'b1;
                end

                if (!cap_active_q) begin
                    cap_active_q <= 1'b1;
                    cap_slot_q <= free_slot_c;
                    cap_beats_q <= 7'd1;
                    cap_tag_seen_q <= '0;
                    if (cap_tag_valid_c && recon_row == 2'd0)
                        cap_tag_seen_q[recon_tag] <= 1'b1;
                    cap_group_tag_q <= recon_tag;
                    slot_busy_q[free_slot_c] <= 1'b1;
                end else begin
                    cap_beats_q <= cap_beats_q + 7'd1;
                    if (cap_tag_valid_c && recon_row == 2'd0) begin
                        cap_tag_seen_q[recon_tag] <= 1'b1;
                        cap_group_tag_q <= recon_tag;
                    end
                end
            end

            if (recon_mb_done) begin
                if (enqueue_c) begin
                    slot_mb_x_q[cap_slot_q] <= recon_mb_x;
                    slot_mb_y_q[cap_slot_q] <= recon_mb_y;
                    slot_effective_qpy_q[cap_slot_q] <= recon_effective_qpy;
                    slot_unfiltered_top_q[cap_slot_q] <= recon_unfiltered_top;
                    slot_inter_q[cap_slot_q] <= recon_inter;
                    slot_mv_l0_x_q[cap_slot_q] <=
                        recon_mv_l0_x;
                    slot_mv_l0_y_q[cap_slot_q] <=
                        recon_mv_l0_y;
                    slot_luma_nz_q[cap_slot_q] <=
                        recon_luma_nz_4x4;
                    cap_active_q <= 1'b0;
                    cap_beats_q <= 7'd0;
                    cap_tag_seen_q <= '0;
                end else begin
                    capture_fault <= 1'b1;
                end
            end

            if (work_release && !work_valid)
                capture_fault <= 1'b1;
            if (work_wr_en && !work_valid)
                capture_fault <= 1'b1;
            // The motion vector limits are in quarter samples.
            if (recon_mb_done &&
                ((recon_mv_l0_x > 16'sd67) || (recon_mv_l0_x < -16'sd67) ||
                 (recon_mv_l0_y > 16'sd19) || (recon_mv_l0_y < -16'sd19)))
                capture_fault <= 1'b1;
            if (release_c)
                slot_busy_q[queue_slot0_q] <= 1'b0;

            unique case ({enqueue_c, release_c})
                2'b10: begin
                    if (queue_count_q == 2'd0)
                        queue_slot0_q <= cap_slot_q;
                    else if (queue_count_q == 2'd1)
                        queue_slot1_q <= cap_slot_q;
                    else
                        capture_fault <= 1'b1;
                    if (queue_count_q != 2'd2)
                        queue_count_q <= queue_count_q + 2'd1;
                end
                2'b01: begin
                    queue_slot0_q <= queue_slot1_q;
                    queue_count_q <= queue_count_q - 2'd1;
                end
                2'b11: begin
                    // Dequeue the oldest and append the just-completed slot.
                    if (queue_count_q == 2'd1) begin
                        queue_slot0_q <= cap_slot_q;
                    end else if (queue_count_q == 2'd2) begin
                        queue_slot0_q <= queue_slot1_q;
                        queue_slot1_q <= cap_slot_q;
                    end else begin
                        capture_fault <= 1'b1;
                    end
                end
                default: begin end
            endcase
        end
    end

    // ---- Bottom edge storage ----
    // Reads return the prior value on a simultaneous write. The filter ignores unavailable
    // neighbours at picture boundaries, so only the read registers need reset.
    always_ff @(posedge clk) begin
        if (rst) begin
            ctx_y_rdata <= 32'd0;
            ctx_cb_rdata <= 16'd0;
            ctx_cr_rdata <= 16'd0;
            ctx_qp_rdata <= 6'd0;
        end else begin
            if (ctx_y_re)
                ctx_y_rdata <= y_bottom_mem_q[ctx_y_raddr];
            if (ctx_y_we)
                y_bottom_mem_q[ctx_y_waddr] <= ctx_y_wdata;

            if (ctx_cb_re)
                ctx_cb_rdata <= cb_bottom_mem_q[ctx_cb_raddr];
            if (ctx_cb_we)
                cb_bottom_mem_q[ctx_cb_waddr] <= ctx_cb_wdata;

            if (ctx_cr_re)
                ctx_cr_rdata <= cr_bottom_mem_q[ctx_cr_raddr];
            if (ctx_cr_we)
                cr_bottom_mem_q[ctx_cr_waddr] <= ctx_cr_wdata;

            if (ctx_qp_re)
                ctx_qp_rdata <= qp_row_mem_q[ctx_qp_raddr];
            if (ctx_qp_we)
                qp_row_mem_q[ctx_qp_waddr] <= ctx_qp_wdata;
        end
    end
endmodule

`default_nettype wire
