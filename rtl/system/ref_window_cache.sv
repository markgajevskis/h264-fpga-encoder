// Copyright 2026 Mark Gajevskis
// SPDX-License-Identifier: Apache-2.0

// Cache a moving window of the reference picture for motion search.
// Present a beat-aligned ref_base with commit_pulse. Commit invalidates the window
// and starts refill from the top. One burst at a time fills circular Y, Cb and Cr
// memories. The command waits for ready and each returning beat transfers in one clock.
//
// Rows from the release count up to but excluding ref_rows_ready have their full search
// margins within the picture. Allow for prefetch through macroblock k+2 before granting k.
// Pulse ref_row_release after all searches of the oldest row finish. This frees space
// for the next row while retaining seven luma and four chroma lines above the window.
//
// Give a word offset from the picture start with its low two bits zero. A resident
// beat returns one clock later with the first sample in bits 7:0. There is no stall.
// A request during commit, outside the window or off alignment sets fault and gives no valid.
`default_nettype none
module ref_window_cache #(
    parameter int W_MBS = 80,
    parameter int H_MBS = 45,
    localparam int SEARCH_PX = 7,
    localparam int W = W_MBS*16,
    localparam int H = H_MBS*16,
    localparam int REF_AW = ($clog2(W*H*3/8)>1)?$clog2(W*H*3/8):1,
    localparam int MB_Y_W = ($clog2(H_MBS)>1)?$clog2(H_MBS):1
)(
    input wire clk, rst,
    // Committed picture base in bytes and release of the oldest search window row.
    input wire commit_pulse,
    input wire [27:0] ref_base,
    input wire ref_row_release,
    // One aligned 16-byte request per clock, addressed in four-byte words.
    input wire pred_rd_valid,
    input wire [REF_AW-1:0] pred_rd_addr,
    output logic pred_rd_data_valid,
    output logic [127:0] pred_rd_beat,
    // Cumulative number of searchable macroblock rows and sticky access error.
    output logic [MB_Y_W:0] ref_rows_ready,
    output logic fault,
    // Read-only burst port. The write channels stay idle.
    output wire m_cmd_valid,
    input wire m_cmd_ready,
    output wire m_cmd_we,
    output wire [27:0] m_cmd_addr,
    output wire [7:0] m_cmd_len,
    output wire m_wdata_valid,
    output wire [127:0] m_wdata,
    output wire [15:0] m_wstrb,
    output wire m_wlast,
    input wire m_rdata_valid,
    output wire m_rdata_ready,
    input wire [127:0] m_rdata,
    input wire m_rlast
);
    // ---- Window geometry ----
    // Round the vertical margin up when converting to chroma lines.
    localparam int CS     = (SEARCH_PX+1)/2;
    localparam int WC     = W/2;
    localparam int HC     = H/2;
    localparam int CB_OFF = W*H;
    localparam int CR_OFF = W*H + WC*HC;
    // Size each ring for two macroblock rows, both search margins and two extra beats.
    localparam int Y_SPAN = (32+2*SEARCH_PX)*W + 32;
    localparam int C_SPAN = (16+2*CS)*WC + 32;
    localparam int RY_BITS = ($clog2(Y_SPAN) > 5) ? $clog2(Y_SPAN) : 5;
    localparam int RC_BITS = ($clog2(C_SPAN) > 5) ? $clog2(C_SPAN) : 5;
    localparam int RY_BEATS = 1 << (RY_BITS-4);
    localparam int RC_BEATS = 1 << (RC_BITS-4);
    // Plane offsets (signed headroom) must also cover the ring index slice.
    localparam int OFF_W   = (($clog2(W*H+1) + 1) > (RY_BITS + 1)) ?
                             ($clog2(W*H+1) + 1) : (RY_BITS + 1);
    localparam int ROW_W   = $clog2(H+1) + 1;

    function automatic int width_of(input int p);  return (p==0) ? W : WC; endfunction
    function automatic int height_of(input int p); return (p==0) ? H : HC; endfunction
    function automatic int lines_per_mb_row(input int p);    return (p==0) ? 16 : 8; endfunction
    function automatic int margin_of(input int p); return (p==0) ? SEARCH_PX : CS; endfunction
    function automatic int poff_of(input int p);
        return (p==0) ? 0 : (p==1) ? CB_OFF : CR_OFF;
    endfunction
    function automatic int imin(input int a, b); return (a<b) ? a : b; endfunction

    // ---- Plane memories ----
    // Each power-of-two ring uses the low bits of the plane's beat index for both ports.
    logic [127:0] ring_y  [RY_BEATS];
    logic [127:0] ring_cb [RC_BEATS];
    logic [127:0] ring_cr [RC_BEATS];

    // Count complete sample lines separately from released macroblock rows.
    logic                active, discard;
    logic [27:0]         base_q;
    logic [MB_Y_W:0]     released;
    logic [ROW_W-1:0]    loaded_rows [3];   // complete rows fetched since commit
    logic [OFF_W-1:0]    hi_off [3];        // = loaded_rows * width
    logic [OFF_W-1:0]    rel_off [3];       // byte offset of the oldest unreleased macroblock row

    typedef enum logic [2:0] {IDLE, PLAN_SEL, PLAN_ROW, PLAN_CMD, CMD, DATA} state_t;
    state_t              state;
    logic                sel_ok_q;
    logic [1:0]          fill_plane;
    logic                mid_row;
    localparam int LEFT_W = $clog2(W_MBS+1);
    logic [OFF_W-1:0]    cursor;             // plane-local byte position
    logic [LEFT_W-1:0]   row_beats_left;     // including the current burst
    logic [4:0]          burst_beats, beat;
    logic [27:0]         cmd_addr_q;

    // ---- Refill priority ----
    // Fill through the lower margin of the second unreleased row, taking Y before Cb before Cr.
    logic [1:0] choose_plane;
    logic       choose_ok;
    always_comb begin
        choose_ok = 1'b0;
        choose_plane = 2'd0;
        for (int p = 2; p >= 0; p--) begin
            int bound;
            bound = imin((int'(released)+2)*lines_per_mb_row(p) + margin_of(p), height_of(p));
            if (int'(loaded_rows[p]) < bound) begin
                choose_ok = 1'b1;
                choose_plane = 2'(p);
            end
        end
    end

    wire [OFF_W-1:0] cursor_next = cursor + (OFF_W'(16));
    wire [OFF_W-5:0] wr_beat = cursor[OFF_W-1:4];

    // Stop at the first of 16 beats, the end of the line or a 4 KiB boundary.
    logic [27:0]       burst_ddr_c;
    logic [4:0]        burst_len_c;
    always_comb begin
        int to4k;
        burst_ddr_c      = base_q + 28'(poff_of(int'(fill_plane)))
                           + 28'({wr_beat, 4'b0000});
        to4k             = (4096 - int'(burst_ddr_c[11:0])) / 16;
        burst_len_c      = 5'(imin(16, imin(int'(row_beats_left), to4k)));
    end

    assign m_cmd_valid   = !rst && state == CMD;
    assign m_cmd_we      = 1'b0;
    assign m_cmd_addr    = cmd_addr_q;
    assign m_cmd_len     = 8'(burst_beats - 5'd1);
    assign m_wdata_valid = 1'b0;
    assign m_wdata       = '0;
    assign m_wstrb       = '0;
    assign m_wlast       = 1'b0;
    assign m_rdata_ready = !rst && state == DATA;

    wire             wr_en   = (state == DATA) && m_rdata_valid && !discard && !commit_pulse;

    always_ff @(posedge clk) begin : ring_write
        if (wr_en) begin
            unique case (fill_plane)
                2'd0:    ring_y [wr_beat[RY_BITS-5:0]] <= m_rdata;
                2'd1:    ring_cb[wr_beat[RC_BITS-5:0]] <= m_rdata;
                default: ring_cr[wr_beat[RC_BITS-5:0]] <= m_rdata;
            endcase
        end
    end

    // ---- Search read port ----
    // Keep the upper search margin above the oldest unreleased row. The high limit
    // excludes any line whose last burst has yet to arrive.
    localparam int RD_BYTES = 16;
    logic [OFF_W+1:0] rd_byte;
    logic [1:0]       rd_plane;
    logic [OFF_W-1:0] rd_off;
    logic             rd_ok;
    always_comb begin
        int lo;
        rd_byte = (OFF_W+2)'(pred_rd_addr) << 2;
        if (int'(rd_byte) < CB_OFF)      rd_plane = 2'd0;
        else if (int'(rd_byte) < CR_OFF) rd_plane = 2'd1;
        else                             rd_plane = 2'd2;
        rd_off = OFF_W'(int'(rd_byte) - poff_of(int'(rd_plane)));
        lo     = int'(rel_off[rd_plane]) - margin_of(int'(rd_plane))*width_of(int'(rd_plane));
        rd_ok  = active && !commit_pulse && int'(rd_byte) < CR_OFF + WC*HC
                 && int'(rd_off) >= lo && int'(rd_off) + RD_BYTES <= int'(hi_off[rd_plane])
                 && (pred_rd_addr[1:0] == 2'b00);
    end

    logic [127:0] q_y, q_cb, q_cr;
    logic [1:0]   q_plane;
    always_ff @(posedge clk) begin : ring_read
        q_y     <= ring_y [rd_off[RY_BITS-1:4]];
        q_cb    <= ring_cb[rd_off[RC_BITS-1:4]];
        q_cr    <= ring_cr[rd_off[RC_BITS-1:4]];
        q_plane <= rd_plane;
    end

    logic [127:0] q_beat;
    always_comb begin
        q_beat = (q_plane == 2'd0) ? q_y : (q_plane == 2'd1) ? q_cb : q_cr;
        pred_rd_beat = q_beat;
    end

    if ((W_MBS % 2) != 0) begin : g_odd_width
        $fatal(1, "ref_window_cache: W_MBS=%0d must be even for aligned chroma lines", W_MBS);
    end
    if ((CB_OFF % 16) != 0 || (CR_OFF % 16) != 0) begin : g_plane_start
        $fatal(1, "ref_window_cache: a chroma plane does not start on a beat");
    end
    if (16*RY_BEATS < Y_SPAN || 16*RC_BEATS < C_SPAN) begin : g_span
        $fatal(1, "ref_window_cache: the resident span exceeds a ring");
    end

    // ---- Read and release checks ----
    always_ff @(posedge clk) begin : control
        if (rst) begin
            state <= IDLE; active <= 1'b0; discard <= 1'b0;
            sel_ok_q <= 1'b0;
            base_q <= '0; cmd_addr_q <= '0;
            released <= '0; ref_rows_ready <= '0; fault <= 1'b0;
            fill_plane <= '0; mid_row <= 1'b0;
            cursor <= '0; row_beats_left <= '0;
            burst_beats <= 5'd1; beat <= '0;
            pred_rd_data_valid <= 1'b0;
            for (int p = 0; p < 3; p++) begin
                loaded_rows[p] <= '0; hi_off[p] <= '0; rel_off[p] <= '0;
            end
        end else begin
            pred_rd_data_valid <= pred_rd_valid && rd_ok;
            if (pred_rd_valid) begin
                assert (rd_ok) else $fatal(1, "ref_window_cache: unaligned or unavailable reference beat");
                if (!rd_ok) fault <= 1'b1;
            end

            if (ref_row_release) begin
                assert (!commit_pulse && active && released < ref_rows_ready
                        && int'(released) < H_MBS)
                    else $fatal(1, "ref_window_cache: invalid row release");
                if (commit_pulse || !active || released >= ref_rows_ready
                    || int'(released) >= H_MBS)
                    fault <= 1'b1;
                else begin
                    released <= released + 1'b1;
                    for (int p = 0; p < 3; p++)
                        rel_off[p] <= rel_off[p] + OFF_W'(lines_per_mb_row(p)*width_of(p));
                end
            end

            // Publish at most one macroblock row per clock, once all three margins are present.
            if (active && int'(ref_rows_ready) < H_MBS
                && int'(loaded_rows[0]) >= imin((int'(ref_rows_ready)+1)*16 + SEARCH_PX, H)
                && int'(loaded_rows[1]) >= imin((int'(ref_rows_ready)+1)*8 + CS, HC)
                && int'(loaded_rows[2]) >= imin((int'(ref_rows_ready)+1)*8 + CS, HC))
                ref_rows_ready <= ref_rows_ready + 1'b1;

            // ---- Refill sequence ----
            // Choose the plane, find the row position and size the burst on successive clocks.
            // Keep the plane and cursor between bursts of the same line.
            unique case (state)
                IDLE: if (active && !commit_pulse) state <= PLAN_SEL;
                PLAN_SEL: begin
                    sel_ok_q <= mid_row || choose_ok;
                    if (!mid_row) fill_plane <= choose_plane;
                    state <= commit_pulse ? IDLE : PLAN_ROW;
                end
                PLAN_ROW: begin
                    if (!mid_row) begin
                        cursor <= hi_off[fill_plane];
                        row_beats_left <= fill_plane == 0 ? LEFT_W'(W_MBS) : LEFT_W'((W_MBS+1)/2);
                    end
                    state <= (commit_pulse || !sel_ok_q) ? IDLE : PLAN_CMD;
                end
                PLAN_CMD: if (commit_pulse) state <= IDLE;
                else begin
                    burst_beats     <= burst_len_c;
                    cmd_addr_q      <= burst_ddr_c;
                    mid_row         <= 1'b1;
                    beat            <= '0;
                    discard         <= 1'b0;
                    state           <= CMD;
                end
                CMD: if (m_cmd_ready) state <= DATA;
                DATA: if (m_rdata_valid) begin
                    // Advance even when discarding. Only complete lines extend the readable range.
                    cursor <= cursor_next;
                    row_beats_left <= row_beats_left - 1'b1;
                    assert (m_rlast == (beat + 5'd1 == burst_beats))
                        else $fatal(1, "ref_window_cache: read last flag disagrees with burst length");
                    if (beat + 5'd1 == burst_beats) begin
                        state <= IDLE;
                        if (!discard && !commit_pulse && row_beats_left == 1) begin
                            mid_row <= 1'b0;
                            loaded_rows[fill_plane] <= loaded_rows[fill_plane] + 1'b1;
                            hi_off[fill_plane] <= cursor_next;
                        end
                    end else begin
                        beat <= beat + 5'd1;
                    end
                end
                default: state <= IDLE;
            endcase

            // Commit takes priority over row completion. Finish any visible command and
            // drain its data without writing it into the next picture's window.
            if (commit_pulse) begin
                base_q <= ref_base;
                active <= 1'b1;
                released <= '0;
                ref_rows_ready <= '0;
                mid_row <= 1'b0;
                for (int p = 0; p < 3; p++) begin
                    loaded_rows[p] <= '0; hi_off[p] <= '0; rel_off[p] <= '0;
                end
                if (state == CMD || state == DATA) discard <= 1'b1;
            end
        end
    end
endmodule
`default_nettype wire
