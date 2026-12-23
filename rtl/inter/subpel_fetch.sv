// Copyright 2026 Mark Gajevskis
// SPDX-License-Identifier: Apache-2.0

// Fetch the 234 reference beats needed for a macroblock's search window.
// Pulse start with the target coordinates when idle and free of faults. Decode the relative
// position, clip it to the picture and form the address in three clocks. Issue one request
// per clock without stalls. The cache must return each 16-byte beat one clock later.
// The window sees a write two clocks after each request, from start+5 through start+238.
//
// A missing response stops requests and writes from the next clock and sets a persistent fault.
// Clear or registered reset cancels the fetch and clears the fault. Clear takes priority over
// start and discards outstanding replies. Already registered outputs can be high during clear.
`default_nettype none

(* use_dsp = "no" *)
module subpel_fetch #(
    parameter int W_MBS = 80,
    parameter int H_MBS = 45,
    localparam int REF_AW = ($clog2(W_MBS*16*H_MBS*16*3/8) > 1) ? $clog2(W_MBS*16*H_MBS*16*3/8) : 1,
    localparam int MB_X_W = ($clog2(W_MBS) > 1) ? $clog2(W_MBS) : 1,
    localparam int MB_Y_W = ($clog2(H_MBS) > 1) ? $clog2(H_MBS) : 1
) (
    input  wire               clk,
    input  wire               rst,
    // Clear to abort. Wait for the last write before starting another fetch.
    input  wire               clear,
    input  wire               start,
    input  wire [MB_X_W-1:0]  target_mb_x,
    input  wire [MB_Y_W-1:0]  target_mb_y,
    // A missing beat requires clear or reset before another start.
    output logic              fault,
    // Cache addresses count 32-bit words. Each request starts on a four-word boundary.
    output logic              pred_rd_valid,
    output logic [REF_AW-1:0] pred_rd_addr,
    input  wire               pred_rd_data_valid,
    input  wire [127:0]       pred_rd_beat,
    // Window writes carry the unclipped destination and edge-extended samples.
    output logic              win_wr_en,
    output logic [5:0]        win_wr_addr,
    output logic [2:0]        win_wr_col,
    output logic [127:0]      win_wr_data
);
    logic busy;
    if ((W_MBS % 2) != 0 || W_MBS < 4) begin : g_width
        $fatal(1, "subpel_fetch: width %0d must be even and at least four macroblocks", W_MBS);
    end
    if (H_MBS < 3) begin : g_height
        $fatal(1, "subpel_fetch: height %0d must be at least three macroblocks", H_MBS);
    end

    localparam int LUMA_H = 16 * H_MBS;
    localparam int CHROMA_H = 8 * H_MBS;
    // Planes are contiguous in memory. An even picture width in macroblocks gives whole chroma beats.
    localparam int CB_BASE = 64 * W_MBS * H_MBS;
    localparam int CR_BASE = 80 * W_MBS * H_MBS;
    localparam int CHROMA_STRIDE = 2 * W_MBS;        // Words per chroma row, twice as many for luma.
    localparam int RW = $clog2(LUMA_H);
    localparam int BW = $clog2(W_MBS);

    localparam logic [1:0] PL_Y = 2'd0, PL_CB = 2'd1, PL_CR = 2'd2;
    localparam logic [1:0] CL_PASS = 2'd0, CL_LEFT = 2'd1, CL_RIGHT = 2'd2;
    localparam logic [2:0] F1 = 3'd0, F2 = 3'd1, F3 = 3'd2, F4 = 3'd3, F5A = 3'd4, F5B = 3'd5,
                           F6 = 3'd6;

    (* keep = "true" *) logic rst_q;
    always_ff @(posedge clk) rst_q <= rst;

    // ---- Fetch order ----
    // Supply the first coarse comparisons early. Rows and beat columns are relative to the target.
    // F1 and F2 cover even luma rows -4..10, beats -1 and 0 first, then beat 1.
    // F3 and F4 cover beats -1..1 of odd rows -3..11 and all rows 12..19.
    // F5A covers beats -2 and 2 of rows -7..22. F5B fills the middle of rows -7..-5 and 20..22.
    // F6 reads Cb then Cr, beats -1..1 of rows -3..10.
    logic [MB_X_W-1:0] mb_x_q;
    logic [MB_Y_W-1:0] mb_y_q;
    logic              d_valid;
    logic [2:0]        d_phase;
    logic [1:0]        d_plane;
    logic signed [5:0] d_row;
    logic signed [2:0] d_beat;

    logic              n_valid;
    logic [2:0]        n_phase;
    logic [1:0]        n_plane;
    logic signed [5:0] n_row;
    logic signed [2:0] n_beat;

    always_comb begin
        n_valid = d_valid;
        n_phase = d_phase;
        n_plane = d_plane;
        n_row = d_row;
        n_beat = d_beat;
        unique case (d_phase)
            F1: if (d_beat == -3'sd1) n_beat = 3'sd0;
                else if (d_row == 6'sd10) begin
                    n_phase = F2; n_row = -6'sd4; n_beat = 3'sd1;
                end else begin
                    n_beat = -3'sd1; n_row = d_row + 6'sd2;
                end
            F2: if (d_row == 6'sd10) begin
                    n_phase = F3; n_row = -6'sd3; n_beat = -3'sd1;
                end else n_row = d_row + 6'sd2;
            F3: if (d_beat != 3'sd1) n_beat = d_beat + 3'sd1;
                else if (d_row == 6'sd11) begin
                    n_phase = F4; n_row = 6'sd12; n_beat = -3'sd1;
                end else begin
                    n_beat = -3'sd1; n_row = d_row + 6'sd2;
                end
            F4: if (d_beat != 3'sd1) n_beat = d_beat + 3'sd1;
                else if (d_row == 6'sd19) begin
                    n_phase = F5A; n_row = -6'sd7; n_beat = -3'sd2;
                end else begin
                    n_beat = -3'sd1; n_row = d_row + 6'sd1;
                end
            F5A: if (d_beat == -3'sd2) n_beat = 3'sd2;
                else if (d_row == 6'sd22) begin
                    n_phase = F5B; n_row = -6'sd7; n_beat = -3'sd1;
                end else begin
                    n_beat = -3'sd2; n_row = d_row + 6'sd1;
                end
            F5B: if (d_beat != 3'sd1) n_beat = d_beat + 3'sd1;
                else if (d_row == 6'sd22) begin
                    n_phase = F6; n_plane = PL_CB; n_row = -6'sd3; n_beat = -3'sd1;
                end else begin
                    n_beat = -3'sd1; n_row = (d_row == -6'sd5) ? 6'sd20 : d_row + 6'sd1;
                end
            default: if (d_beat != 3'sd1) n_beat = d_beat + 3'sd1;
                else if (d_row == 6'sd10) begin
                    if (d_plane == PL_CB) begin
                        n_plane = PL_CR; n_row = -6'sd3; n_beat = -3'sd1;
                    end else n_valid = 1'b0;
                end else begin
                    n_beat = -3'sd1; n_row = d_row + 6'sd1;
                end
        endcase
    end

    // ---- Picture edges ----
    // One beat spans two chroma macroblock widths. Clip the cache row and beat separately,
    // keeping the side of any horizontal overrun so the response can repeat the nearest pixel.
    logic [RW-1:0] row_cl_c;
    logic [BW-1:0] beat_cl_c;
    logic [1:0]    clamp_c;
    logic [5:0]    waddr_c;
    logic [2:0]    wcol_c;

    always_comb begin
        int y0, h_last, b0, beats, r, b, row0;
        if (d_plane == PL_Y) begin
            y0 = 16 * int'(mb_y_q);
            h_last = LUMA_H - 1;
            b0 = int'(mb_x_q);
            beats = W_MBS;
            row0 = 7;
        end else begin
            y0 = 8 * int'(mb_y_q);
            h_last = CHROMA_H - 1;
            b0 = int'(mb_x_q) / 2;
            beats = W_MBS / 2;
            row0 = (d_plane == PL_CB) ? 35 : 51;
        end
        r = y0 + int'(d_row);
        b = b0 + int'(d_beat);
        if (r < 0) r = 0;
        else if (r > h_last) r = h_last;
        if (b < 0) begin
            clamp_c = CL_LEFT;
            b = 0;
        end else if (b >= beats) begin
            clamp_c = CL_RIGHT;
            b = beats - 1;
        end else begin
            clamp_c = CL_PASS;
        end
        row_cl_c = RW'(r);
        beat_cl_c = BW'(b);
        waddr_c = 6'(row0 + int'(d_row));
        wcol_c = 3'(int'(d_beat) + 2);
    end

    logic          c_valid;
    logic [1:0]    c_plane;
    logic [RW-1:0] c_row;
    logic [BW-1:0] c_beat;
    logic [1:0]    c_clamp;
    logic [5:0]    c_waddr;
    logic [2:0]    c_wcol;

    // ---- Cache address ----
    // Scale the row by the chroma stride, doubling the result for luma.
    logic [REF_AW:0] row_words_c;
    logic [REF_AW:0] base_c;
    logic [REF_AW-1:0] addr_c;

    always_comb begin
        // One shift per set bit of the constant stride (bits 5 and 7 at 80 MBs).
        // Include the high bit when the stride itself is a power of two.
        row_words_c = '0;
        for (int unsigned b = 0; b < $clog2(CHROMA_STRIDE + 1); b++) begin
            if (CHROMA_STRIDE[b])
                row_words_c = row_words_c + ((REF_AW+1)'(c_row) << b);
        end
        if (c_plane == PL_Y) row_words_c = row_words_c << 1;
        base_c = (c_plane == PL_Y) ? '0 : (c_plane == PL_CB) ? (REF_AW+1)'(CB_BASE)
                                                             : (REF_AW+1)'(CR_BASE);
        addr_c = REF_AW'(base_c + row_words_c + ((REF_AW+1)'(c_beat) << 2));
    end

    logic        a_valid;
    logic [1:0]  a_clamp;
    logic [5:0]  a_waddr;
    logic [2:0]  a_wcol;

    // ---- Response and window write ----
    // Delay the destination and replication choice to match the cache response.
    logic        r_pending;
    logic [1:0]  r_clamp;
    logic [5:0]  r_waddr;
    logic [2:0]  r_wcol;
    logic [7:0]  wcount_q;

    assign pred_rd_valid = a_valid;

    wire miss = r_pending && !pred_rd_data_valid;
    wire go = start && !fault;

    always_ff @(posedge clk) begin
        if (rst_q) begin
            mb_x_q <= '0;
            mb_y_q <= '0;
            d_valid <= 1'b0;
            d_phase <= F1;
            d_plane <= PL_Y;
            d_row <= -6'sd4;
            d_beat <= -3'sd1;
            c_valid <= 1'b0;
            c_plane <= PL_Y;
            c_row <= '0;
            c_beat <= '0;
            c_clamp <= CL_PASS;
            c_waddr <= '0;
            c_wcol <= '0;
            a_valid <= 1'b0;
            pred_rd_addr <= '0;
            a_clamp <= CL_PASS;
            a_waddr <= '0;
            a_wcol <= '0;
            r_pending <= 1'b0;
            r_clamp <= CL_PASS;
            r_waddr <= '0;
            r_wcol <= '0;
            win_wr_en <= 1'b0;
            win_wr_addr <= '0;
            win_wr_col <= '0;
            win_wr_data <= '0;
            wcount_q <= '0;
            busy <= 1'b0;
            fault <= 1'b0;
        end else begin
            if (go) begin
                mb_x_q <= target_mb_x;
                mb_y_q <= target_mb_y;
                d_valid <= 1'b1;
                d_phase <= F1;
                d_plane <= PL_Y;
                d_row <= -6'sd4;
                d_beat <= -3'sd1;
                c_valid <= 1'b0;
                a_valid <= 1'b0;
                wcount_q <= '0;
                busy <= 1'b1;
                fault <= 1'b0;
            end else begin
                d_valid <= n_valid;
                d_phase <= n_phase;
                d_plane <= n_plane;
                d_row <= n_row;
                d_beat <= n_beat;
                c_valid <= d_valid;
                c_plane <= d_plane;
                c_row <= row_cl_c;
                c_beat <= beat_cl_c;
                c_clamp <= clamp_c;
                c_waddr <= waddr_c;
                c_wcol <= wcol_c;
                a_valid <= c_valid;
                pred_rd_addr <= addr_c;
                a_clamp <= c_clamp;
                a_waddr <= c_waddr;
                a_wcol <= c_wcol;
            end

            // A miss also discards any request issued in the clock of the missing response.
            r_pending <= pred_rd_valid && !miss;
            r_clamp <= a_clamp;
            r_waddr <= a_waddr;
            r_wcol <= a_wcol;
            win_wr_en <= r_pending && pred_rd_data_valid;
            win_wr_addr <= r_waddr;
            win_wr_col <= r_wcol;
            unique case (r_clamp)
                CL_LEFT:  win_wr_data <= {16{pred_rd_beat[7:0]}};
                CL_RIGHT: win_wr_data <= {16{pred_rd_beat[127:120]}};
                default:  win_wr_data <= pred_rd_beat;
            endcase

            if (win_wr_en && !go) begin
                wcount_q <= wcount_q + 8'd1;
                if (wcount_q == 8'd233) begin
                    busy <= 1'b0;
                end
            end

            if (miss) begin
                fault <= 1'b1;
                busy <= 1'b0;
                d_valid <= 1'b0;
                c_valid <= 1'b0;
                a_valid <= 1'b0;
            end
            if (clear) begin
                d_valid <= 1'b0;
                c_valid <= 1'b0;
                a_valid <= 1'b0;
                r_pending <= 1'b0;
                win_wr_en <= 1'b0;
                wcount_q <= '0;
                busy <= 1'b0;
                fault <= 1'b0;
            end
        end
    end

`ifndef SYNTHESIS
    // Check start conditions, target bounds and the one-clock cache response.
    always_ff @(posedge clk) begin
        if (!rst && !rst_q && !clear) begin
            if (start && busy) $fatal(1, "subpel_fetch: start while a fetch is busy");
            if (start && fault) $fatal(1, "subpel_fetch: start while faulted (clear first)");
            if (miss)
                $fatal(1, "subpel_fetch: missing beat response (window address %0d, column %0d)",
                       r_waddr, r_wcol);
            if (start && (int'(target_mb_x) >= W_MBS || int'(target_mb_y) >= H_MBS))
                $fatal(1, "subpel_fetch: target (%0d, %0d) outside the picture", target_mb_x, target_mb_y);
        end
    end
`endif
endmodule

`default_nettype wire
