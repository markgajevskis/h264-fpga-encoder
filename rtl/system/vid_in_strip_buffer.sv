// Copyright 2026 Mark Gajevskis
// SPDX-License-Identifier: Apache-2.0

// Buffer incoming 4:2:0 video in circular memories for source macroblock reads.
// For each pair of luma lines send the even line, a line of Cb/Cr pairs, then the odd
// line. Each line has W/2 beats, low byte first. Mark only the first beat of the picture
// with s_tuser and the last of each line with s_tlast. Hold a valid beat until ready.
// A picture ends CROP_BOTTOM lines before the end of its last strip.
//
// A strip becomes readable after its sixteenth luma line, the last one after the last line
// of the picture. Read only received lines of complete, unreleased strips. Addresses count
// bytes from the start of each plane. An even luma address returns two bytes one clock
// later and the result holds between reads. Chroma reads both planes every clock with the
// same latency. Only rc_valid updates the plane selection.
//
// Pulse src_row_release after the last use of a strip. Its space becomes available next
// clock. The final release enables the next picture and clears src_rows_ready. Framing,
// release and enabled read errors set fault until reset.
`default_nettype none

module vid_in_strip_buffer #(
    parameter int W_MBS = 80,
    parameter int H_MBS = 45,
    parameter int STRIP_LINES = 40,
    parameter int CROP_BOTTOM = 0,
    localparam int W = W_MBS * 16,
    localparam int H = H_MBS * 16,
    localparam int LINES = H - CROP_BOTTOM,
    localparam int YA = $clog2(W * H),
    localparam int CA = $clog2((W/2) * (H/2)),
    localparam int MB_Y_W = ($clog2(H_MBS) > 1) ? $clog2(H_MBS) : 1
) (
    input  wire clk,
    input  wire rst,
    // AXI4-Stream video with picture start on s_tuser and line end on s_tlast.
    input  wire s_tvalid,
    output wire s_tready,
    input  wire [15:0] s_tdata,
    input  wire s_tuser,
    input  wire s_tlast,
    // Concurrent luma pair and single chroma sample reads.
    input  wire ry_valid,
    input  wire [YA-1:0] ry_addr,
    output logic [15:0] ry_data,
    input  wire rc_valid,
    input  wire rc_is_cr,
    input  wire [CA-1:0] rc_addr,
    output wire [7:0] rc_data,
    // Cumulative number of complete strips and release of the oldest one.
    output wire [MB_Y_W:0] src_rows_ready,
    input  wire src_row_release,
    // Enable address checks during encoding. Ignore speculative reads outside that interval.
    input  wire rd_check,
    output logic fault
);
    logic frame_active;
    localparam int Y_ROW_BYTES = 16 * W;          // one MB row of luma
    localparam int C_ROW_BYTES = 8 * (W/2);       // one MB row of one chroma plane
    // A grant can start a fetch in the following macroblock row. Keep room for two rows and
    // a pair of lines for incoming data.
    localparam int MIN_LINES = 34;
    localparam bit BAD_LINES = STRIP_LINES < MIN_LINES || STRIP_LINES % 2 != 0;
    localparam int Y_RING = STRIP_LINES * W;
    localparam int C_RING = Y_RING / 4;
    localparam int RYB = $clog2(Y_RING);
    localparam int RCB = $clog2(C_RING);
    // Allow room for plane offsets even if the picture is smaller than the ring.
    localparam int OW  = ($clog2(W * H + 1) + 1 > RYB) ? $clog2(W * H + 1) + 1 : RYB;

    // ---- Input positions and readable ranges ----
    logic [OW-1:0]     y_wr, c_wr;               // next byte: ring position
    logic [$clog2(W/2+1)-1:0] wr_col;
    logic [$clog2(H+1)-1:0]   wr_row;
    logic              chroma_line, input_done;
    logic [MB_Y_W:0]   completed, released;
    // Row-ownership offsets (bytes), maintained by addition.
    logic [OW-1:0]     y_lo, y_hi, c_lo, c_hi;   // [released, completed) rows

    logic [7:0] rd_cb_q, rd_cr_q;
    logic       rd_iscr_q;

    wire            line_free;       // the ring has room for the line being written
    wire            take = s_tvalid && s_tready;
    localparam int TW = $clog2(W * H + Y_RING + 1);
    localparam int HW = $clog2(STRIP_LINES / 16 + 2);
    // ---- Circular addressing ----
    // The readable span can cross one wrap point. Subtract the ring base on the corresponding
    // side of that point. Each chroma plane has a quarter as many bytes as luma.
    logic [TW-1:0] y_base, y_top;
    wire  [TW-1:0] c_base = y_base >> 2, c_top = y_top >> 2;
    // Ring positions of the read addresses.
    wire  [RYB-2:0] y_rd = (RYB-1)'((TW'(ry_addr) - (TW'(ry_addr) >= y_top ? y_top : y_base)) >> 1);
    wire  [RCB-1:0] c_rd = RCB'(TW'(rc_addr) - (TW'(rc_addr) >= c_top ? c_top : c_base));
    ring_ram #(.DEPTH(Y_RING / 2)) u_y (
        .clk(clk), .we(take && !chroma_line), .waddr(y_wr[RYB-1:1]), .wdata(s_tdata),
        .re(ry_valid), .raddr(y_rd), .rdata(ry_data));
    ring_ram #(.DEPTH(C_RING)) u_c (
        .clk(clk), .we(take && chroma_line), .waddr(c_wr[RCB-1:0]), .wdata(s_tdata),
        .re(1'b1), .raddr(c_rd), .rdata({rd_cr_q, rd_cb_q}));
    always_ff @(posedge clk) begin
        if (rst || !frame_active) begin
            y_base <= '0; y_top <= TW'(Y_RING);
        end else if (int'(y_lo) >= int'(y_top)) begin
            y_base <= y_top; y_top <= y_top + TW'(Y_RING);
        end
    end
    // Include the partial strip so the input can stop between macroblock row boundaries.
    wire [HW-1:0] rows_held = HW'(completed) - HW'(released);
    assign line_free = {rows_held, wr_row[3:0]} != (HW+4)'(STRIP_LINES);

    assign s_tready = !rst && !input_done && line_free;
    assign src_rows_ready = completed;
    assign rc_data = rd_iscr_q ? rd_cr_q : rd_cb_q;

    if (BAD_LINES) begin : g_bad_lines
        $fatal(1, "vid_in_strip_buffer: STRIP_LINES=%0d must be even and at least %0d",
               STRIP_LINES, MIN_LINES);
    end

    always_ff @(posedge clk)
        if (rc_valid)
            rd_iscr_q <= rc_is_cr;

    wire y_bad = !frame_active || ry_addr[0] || int'(ry_addr) >= W*LINES
                 || int'(ry_addr) < int'(y_lo) || int'(ry_addr) >= int'(y_hi);
    wire c_bad = !frame_active || int'(rc_addr) >= (W/2)*(LINES/2)
                 || int'(rc_addr) < int'(c_lo) || int'(rc_addr) >= int'(c_hi);

    // ---- Picture and strip boundaries ----
    // Release advances the lower read limits. Only a complete strip advances the upper limits.
    always_ff @(posedge clk) begin
        if (rst) begin
            y_wr <= '0; c_wr <= '0; wr_col <= '0; wr_row <= '0;
            completed <= '0; released <= '0;
            y_lo <= '0; y_hi <= '0; c_lo <= '0; c_hi <= '0;
            chroma_line <= 1'b0; input_done <= 1'b0;
            frame_active <= 1'b0; fault <= 1'b0;
        end else begin
            if (rd_check && ry_valid && y_bad) fault <= 1'b1;
            if (rd_check && rc_valid && c_bad) fault <= 1'b1;
            if (src_row_release) begin
                if (!frame_active || released >= completed) begin
                    fault <= 1'b1;
                end else if (int'(released) == H_MBS-1) begin
                    frame_active <= 1'b0; input_done <= 1'b0;
                    completed <= '0; released <= '0;
                    y_wr <= '0; c_wr <= '0; wr_col <= '0; wr_row <= '0;
                    y_lo <= '0; y_hi <= '0; c_lo <= '0; c_hi <= '0;
                    chroma_line <= 1'b0;
                end else begin
                    released <= released + 1'b1;
                    y_lo <= y_lo + OW'(Y_ROW_BYTES);
                    c_lo <= c_lo + OW'(C_ROW_BYTES);
                end
            end
            // An even luma line and its chroma line share wr_row. Only an odd line can finish a strip.
            if (s_tvalid && s_tready) begin
                frame_active <= 1'b1;
                if (s_tuser != (!frame_active) || s_tlast != (int'(wr_col) == W/2-1))
                    fault <= 1'b1;
                if (chroma_line) c_wr <= (int'(c_wr) == C_RING-1) ? '0 : c_wr + 1'b1;
                else             y_wr <= (int'(y_wr) == Y_RING-2) ? '0 : y_wr + OW'(2);
                if (int'(wr_col) == W/2-1) begin
                    wr_col <= '0;
                    if (chroma_line) begin
                        chroma_line <= 1'b0;
                        wr_row <= wr_row + 1'b1;
                    end else if (!wr_row[0]) begin
                        chroma_line <= 1'b1;
                    end else begin
                        wr_row <= wr_row + 1'b1;
                        if (wr_row[3:0] == 4'd15 || (CROP_BOTTOM != 0 && int'(wr_row) == LINES-1)) begin
                            completed <= completed + 1'b1;
                            y_hi <= y_hi + OW'(Y_ROW_BYTES);
                            c_hi <= c_hi + OW'(C_ROW_BYTES);
                        end
                        if (int'(wr_row) == LINES-1)
                            input_done <= 1'b1;
                    end
                end else begin
                    wr_col <= wr_col + 1'b1;
                end
            end
        end
    end
endmodule
`default_nettype wire
