// Copyright 2026 Mark Gajevskis
// SPDX-License-Identifier: Apache-2.0

// mb_source_stream fills four slots with source macroblocks for the engine and motion search.
//
// Reads can begin as soon as reset ends. Pulse frame_start to discard any earlier data,
// clear the slots and restart at macroblock zero. A fill issues two luma samples and one
// chroma sample per clock for 128 clocks. Return each read one clock later without stalls.
// The last return completes the fill. The following edge can present it to the engine.
// The last CROP_BOTTOM lines of the last macroblock row have no source. Read the line above
// them again for each one, and half as many times in each chroma plane.
//
// Hold src_req and the raster position until src_valid. A grant requires matching coordinates
// and index, a complete presented slot and grant_enable. Macroblock k occupies slot k modulo 4.
// The engine keeps it until src_release. The source can fill one position ahead and waits
// if that slot is in use. The engine and search each read one aligned word per clock with
// one clock of latency, first sample in bits 7:0.

`default_nettype none

module mb_source_stream #(
    parameter int W_MBS = 80,
    parameter int H_MBS = 45,
    parameter int CROP_BOTTOM = 0,
    localparam int N_MBS    = W_MBS * H_MBS,
    localparam int MB_X_W   = ($clog2(W_MBS) > 1) ? $clog2(W_MBS) : 1,
    localparam int MB_Y_W   = ($clog2(H_MBS) > 1) ? $clog2(H_MBS) : 1,
    localparam int MB_IDX_W = ($clog2(N_MBS) > 1) ? $clog2(N_MBS) : 1,
    localparam int CTR_W    = MB_IDX_W + 1,
    localparam int LUMA_W   = W_MBS * 16,
    localparam int LUMA_H   = H_MBS * 16,
    localparam int YA       = $clog2(LUMA_W * LUMA_H),
    localparam int CA       = $clog2((LUMA_W / 2) * (LUMA_H / 2)),
    localparam int CHROMA_W = LUMA_W / 2,
    // Row steps start at the last request in a row. Macroblock row steps start at the
    // top left sample of the last macroblock in a strip.
    localparam int Y_ROW_STEP = LUMA_W - 14,
    localparam int C_ROW_STEP = CHROMA_W - 7,
    localparam int Y_MB_ROW_STEP = 15 * LUMA_W + 16,
    localparam int C_MB_ROW_STEP = 7 * CHROMA_W + 8
) (
    // Synchronous reset and start of a picture.
    input  wire clk,
    input  wire rst,
    input  wire frame_start,

    // Raster request and grant. src_bundle_ready indicates availability even without a request.
    // Ignore src_valid during rst and frame_start.
    input  wire                   src_req,
    input  wire [MB_X_W-1:0]      src_mb_x,
    input  wire [MB_Y_W-1:0]      src_mb_y,
    input  wire [MB_IDX_W-1:0]    src_mb_idx,
    input  wire                   grant_enable,
    output logic                  src_valid,
    output logic                  src_bundle_ready,
    // Search can read the following slot, (src_slot + 1) modulo 4, while it awaits presentation.
    output logic                  next_bundle_ready,

    // Engine slot, word read and independent release of a previously granted slot.
    output wire [1:0]             src_slot,
    input  wire [8:0]             src_rd_addr,
    output wire [31:0]            src_rd_data,
    input  wire                  src_release,
    input  wire [1:0]             src_release_slot,

    // Search reads luma rows 0..15 at columns 0, 4, 8 or 12. The low two column bits are ignored.
    input  wire [1:0]             current_rd_slot,
    input  wire [3:0]             current_rd_row,
    input  wire [3:0]             current_rd_first,
    output logic [31:0]           current_rd_data,

    // Byte addresses in each plane. Read Y in pairs and Cb then Cr one byte at a time.
    output logic                  ry_valid,
    output logic [YA-1:0]         ry_addr,
    input  wire [15:0]            ry_data,
    output logic                  rc_valid,
    output logic                  rc_is_cr,
    output logic [CA-1:0]         rc_addr,
    input  wire [7:0]             rc_data,

    // prime_done pulses on completion of the second fill, or the only fill for one macroblock.
    // A mismatched request sets the error flag until reset or frame_start.
    output logic                  prime_done,
    output logic                  req_order_violation_q
);

    // ---- Slot state ----
    // A complete fill waits behind the presented macroblock. A grant marks its slot in use.
    logic [3:0] buf_ready;
    logic [3:0] leased_q;
    logic fill_full_q, pres_valid_q;

    // Engine address bits 8:7 select the slot. Words 0..63 hold Y, 64..79 Cb and 80..95 Cr.
    wire [7:0] core_y_addr = {src_rd_addr[8:7], src_rd_addr[5:0]};
    wire [6:0] core_c_addr = {src_rd_addr[4], src_rd_addr[8:7], src_rd_addr[3:0]};

    // Both counters need to represent the position just beyond the last macroblock.
    logic [CTR_W-1:0] cur_idx_q;
    logic [CTR_W-1:0] issued_upto_q;
    logic [MB_X_W-1:0] cur_mb_x_q;
    logic [MB_Y_W-1:0] cur_mb_y_q;

    wire [1:0] cur_slot = 2'(cur_idx_q);
    assign src_slot = cur_slot;

    wire [MB_IDX_W-1:0] exp_mb_idx = MB_IDX_W'(int'(cur_idx_q));
    wire req_match = (src_mb_x == cur_mb_x_q) &&
                     (src_mb_y == cur_mb_y_q) &&
                     (src_mb_idx == exp_mb_idx);

    wire grant = src_req && req_match && pres_valid_q && grant_enable;

    assign src_valid = grant;
    assign src_bundle_ready = buf_ready[cur_slot] && pres_valid_q;
    assign next_bundle_ready = fill_full_q && pres_valid_q;

    typedef enum logic { F_IDLE, F_RUN } fstate_t;
    fstate_t fstate_q;

    logic [CTR_W-1:0] target_idx_q;
    logic [1:0]       target_slot_q;
    logic [MB_X_W-1:0] target_mb_x_q;
    logic [YA-1:0]    target_y_base_q;
    logic [CA-1:0]    target_c_base_q;
    logic [YA-1:0]    y_addr_q;
    logic [CA-1:0]    c_addr_q;
    logic [2:0]       y_col_q;
    logic [2:0]       c_col_q;
    logic [7:0]       y_issue_q;
    logic [6:0]       y_capture_idx_q;
    logic             y_capture_valid_q;
    logic [7:0]       c_issue_q;
    logic [6:0]       c_capture_idx_q; // 0..63 Cb, 64..127 Cr
    logic             c_capture_valid_q;

    // ---- Word assembly and synchronous reads ----
    // Each second luma pair completes a word in both copies. The extra luma copy lets search
    // read independently while the engine reads and a third slot fills. Chroma takes four bytes.
    (* ram_style = "block" *) logic [31:0] core_y [0:255];
    (* ram_style = "block" *) logic [31:0] copy_y [0:255];
    (* ram_style = "block" *) logic [31:0] core_c [0:127];
    logic [15:0] y_low;
    logic [23:0] c_low;
    logic [31:0] y_q, c_q;
    logic is_c_q;
    wire filling = !rst && !frame_start && fstate_q == F_RUN;
    wire [7:0] y_wr = {target_slot_q, y_capture_idx_q[6:1]};
    wire [6:0] c_wr = {c_capture_idx_q[6], target_slot_q, c_capture_idx_q[5:2]};
    always_ff @(posedge clk) begin
        if (filling && y_capture_valid_q) begin
            y_low <= ry_data;
            if (y_capture_idx_q[0]) begin
                core_y[y_wr] <= {ry_data, y_low};
                copy_y[y_wr] <= {ry_data, y_low};
            end
        end
        if (filling && c_capture_valid_q) begin
            c_low <= {rc_data, c_low[23:8]};
            if (c_capture_idx_q[1:0] == 2'd3)
                core_c[c_wr] <= {rc_data, c_low};
        end

        y_q <= core_y[core_y_addr];
        c_q <= core_c[core_c_addr];
        is_c_q <= src_rd_addr[6];
        current_rd_data <= copy_y[{current_rd_slot, current_rd_row,
                                    current_rd_first[3:2]}];
    end
    assign src_rd_data = is_c_q ? c_q : y_q;

    // ---- Fill scheduling ----
    // Do not pass an unpresented fill or overwrite a slot the engine can read.
    wire may_issue = (issued_upto_q < CTR_W'(N_MBS)) &&
                     (issued_upto_q <= cur_idx_q + 1'b1) &&
                     !fill_full_q && !leased_q[2'(issued_upto_q)];

    // Repeat the last line that has a source. The row flag settles during the first line of a fill.
    logic short_row_q;
    always_ff @(posedge clk)
        short_row_q <= CROP_BOTTOM != 0 && target_idx_q >= CTR_W'(N_MBS - W_MBS);
    wire y_repeat = short_row_q && 5'(y_issue_q[6:3]) + 5'(CROP_BOTTOM) >= 5'd15;
    wire c_repeat = short_row_q && 4'(c_issue_q[5:3]) + 4'(CROP_BOTTOM / 2) >= 4'd7;

    always_comb begin
        ry_valid = (fstate_q == F_RUN) && (y_issue_q < 8'd128);
        rc_valid = (fstate_q == F_RUN) && (c_issue_q < 8'd128);
        rc_is_cr = c_issue_q[6];
        ry_addr  = y_addr_q;
        rc_addr  = c_addr_q;
    end

    always_ff @(posedge clk) begin
        if (rst) begin
            fstate_q      <= F_IDLE;
            target_idx_q  <= '0;
            target_slot_q  <= 2'd0;
            target_mb_x_q <= '0;
            target_y_base_q <= '0;
            target_c_base_q <= '0;
            y_addr_q      <= '0;
            c_addr_q      <= '0;
            y_col_q       <= '0;
            c_col_q       <= '0;
            y_issue_q     <= '0;
            y_capture_idx_q <= '0;
            y_capture_valid_q <= 1'b0;
            c_issue_q     <= '0;
            c_capture_idx_q <= '0;
            c_capture_valid_q <= 1'b0;
            cur_idx_q     <= '0;
            issued_upto_q <= '0;
            cur_mb_x_q    <= '0;
            cur_mb_y_q    <= '0;
            prime_done    <= 1'b0;
            req_order_violation_q <= 1'b0;
            buf_ready <= '0;
            leased_q <= '0;
            fill_full_q  <= 1'b0;
            pres_valid_q <= 1'b0;
        end else begin
            prime_done <= 1'b0;

            if (frame_start) begin
                fstate_q      <= F_RUN;
                target_idx_q  <= '0;
                target_slot_q  <= 2'd0;
                target_mb_x_q <= '0;
                target_y_base_q <= '0;
                target_c_base_q <= '0;
                y_addr_q      <= '0;
                c_addr_q      <= '0;
                y_col_q       <= '0;
                c_col_q       <= '0;
                y_issue_q     <= '0;
                y_capture_valid_q <= 1'b0;
                c_issue_q     <= '0;
                c_capture_valid_q <= 1'b0;
                cur_idx_q     <= '0;
                issued_upto_q <= '0;
                cur_mb_x_q    <= '0;
                cur_mb_y_q    <= '0;
                buf_ready <= '0;
                leased_q <= '0;
                fill_full_q   <= 1'b0;
                pres_valid_q  <= 1'b0;
                req_order_violation_q <= 1'b0;
            end else begin
                if (src_req && !req_match)
                    req_order_violation_q <= 1'b1;

                // A waiting fill can take the place of a granted macroblock on the same edge.
                if (grant)
                    pres_valid_q <= 1'b0;
                if (fill_full_q && (grant || !pres_valid_q)) begin
                    pres_valid_q <= 1'b1;
                    fill_full_q  <= 1'b0;
                end

                if (src_release)
                    leased_q[src_release_slot] <= 1'b0;
                if (grant) begin
                    leased_q[cur_slot] <= 1'b1;
                    buf_ready[cur_slot] <= 1'b0;
                    cur_idx_q <= cur_idx_q + 1'b1;
                    if (cur_mb_x_q == MB_X_W'(W_MBS - 1)) begin
                        cur_mb_x_q <= '0;
                        cur_mb_y_q <= cur_mb_y_q + 1'b1;
                    end else begin
                        cur_mb_x_q <= cur_mb_x_q + 1'b1;
                    end
                end

                unique case (fstate_q)
                    F_IDLE: begin
                        if (may_issue) begin
                            target_idx_q <= issued_upto_q;
                            target_slot_q <= 2'(issued_upto_q);
                            y_addr_q <= target_y_base_q;
                            c_addr_q <= target_c_base_q;
                            y_col_q <= '0;
                            c_col_q <= '0;
                            y_issue_q <= '0;
                            y_capture_valid_q <= 1'b0;
                            c_issue_q <= '0;
                            c_capture_valid_q <= 1'b0;
                            fstate_q <= F_RUN;
                        end
                    end

                    // Delay each capture index with the read. Both planes issue eight reads per row.
                    F_RUN: begin
                        y_capture_valid_q <= ry_valid;
                        if (ry_valid) begin
                            y_capture_idx_q <= y_issue_q[6:0];
                            y_issue_q <= y_issue_q + 8'd1;
                            if (y_col_q == 3'd7) begin
                                y_col_q <= '0;
                                y_addr_q <= y_repeat ? y_addr_q - YA'(14) : y_addr_q + YA'(Y_ROW_STEP);
                            end else begin
                                y_col_q <= y_col_q + 1'b1;
                                y_addr_q <= y_addr_q + YA'(2);
                            end
                        end
                        c_capture_valid_q <= rc_valid;
                        if (rc_valid) begin
                            c_capture_idx_q <= c_issue_q[6:0];
                            c_issue_q <= c_issue_q + 8'd1;
                            // Cr starts at the same address in its own plane as Cb.
                            if (c_issue_q == 8'd63) begin
                                c_col_q <= '0;
                                c_addr_q <= target_c_base_q;
                            end else if (c_col_q == 3'd7) begin
                                c_col_q <= '0;
                                c_addr_q <= c_repeat ? c_addr_q - CA'(7) : c_addr_q + CA'(C_ROW_STEP);
                            end else begin
                                c_col_q <= c_col_q + 1'b1;
                                c_addr_q <= c_addr_q + CA'(1);
                            end
                        end

                        // Publish only after both final writes. Advance the two bases in raster order.
                        if (y_capture_valid_q &&
                            (y_capture_idx_q == 7'd127) &&
                            c_capture_valid_q &&
                            (c_capture_idx_q == 7'd127)) begin
                            buf_ready[target_slot_q] <= 1'b1;
                            fill_full_q <= 1'b1;
                            issued_upto_q <= target_idx_q + 1'b1;
                            if (target_mb_x_q == MB_X_W'(W_MBS - 1)) begin
                                target_mb_x_q <= '0;
                                target_y_base_q <= target_y_base_q +
                                                   YA'(Y_MB_ROW_STEP);
                                target_c_base_q <= target_c_base_q +
                                                   CA'(C_MB_ROW_STEP);
                            end else begin
                                target_mb_x_q <= target_mb_x_q + 1'b1;
                                target_y_base_q <= target_y_base_q + YA'(16);
                                target_c_base_q <= target_c_base_q + CA'(8);
                            end
                            if ((N_MBS > 1 &&
                                 target_idx_q == CTR_W'(1)) ||
                                (N_MBS == 1 &&
                                 target_idx_q == CTR_W'(0)))
                                prime_done <= 1'b1;
                            y_capture_valid_q <= 1'b0;
                            c_capture_valid_q <= 1'b0;
                            fstate_q <= F_IDLE;
                        end
                    end

                    default: fstate_q <= F_IDLE;
                endcase
            end
        end
    end

`ifndef SYNTHESIS
    // Check that fills, grants and releases respect the slot state.
    always_ff @(posedge clk) begin
        if (!rst && !frame_start) begin
            if (fstate_q == F_RUN && (y_capture_valid_q || c_capture_valid_q) &&
                leased_q[target_slot_q])
                $fatal(1, "mb_source_stream: fill writes slot %0d while it is in use",
                       target_slot_q);
            if (grant && (leased_q[cur_slot] || !buf_ready[cur_slot]))
                $fatal(1, "mb_source_stream: granted busy or incomplete slot %0d",
                       cur_slot);
            if (src_release && !leased_q[src_release_slot])
                $fatal(1, "mb_source_stream: released slot %0d that is not in use",
                       src_release_slot);
        end
    end
`endif
endmodule

`default_nettype wire
