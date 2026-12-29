// Copyright 2026 Mark Gajevskis
// SPDX-License-Identifier: Apache-2.0

// Self-checking test bench of h264_enc_720p (AXI4 = 0) and h264_enc_720p_axi4
// (AXI4 = 1), in plain SystemVerilog: no DPI and no other language.
//
// It codes the pictures of one test vector and compares every byte of the
// stream and, at each picture_done, the reconstruction in the reference memory
// with the files of the reference model. The requests, the video, the reader of
// the stream and the memory pause at random.
// A run that passes prints one line that begins with TEST PASS. Any failure ends
// the simulation through $fatal: a check of the bench prints TEST FAIL and its
// reason, a check inside the encoder prints a message of its own.
//
// Options:
//   +vec=<path>         the vector: path of its files without the extension
//   +lat=<n>            wait clocks of the memory, 0 or more (20): an answer comes
//                       n + 1 clocks after its command and data at the earliest
//   +stall=<n>          pauses, 0 to 90 (25): n percent of the single clocks and
//                       n / 8 percent of the blocks of 64 clocks, chosen independently
//                       for each channel. With AXI4 = 0 a command waits when
//                       one of the two address channels pauses
//   +seed=<n>           seed of the pauses (1)
//   +timeout=<n>        clocks after which the test fails (by picture size)
//   +clk_ns=<t>         period of clk in ns, 1 to 1000 (10.0)
//   +axi_ns=<t>         period of axi_clk in ns, 1 to 1000 (7.7)
//   +reset_at=<n>       a second reset, n clocks of clk after the bench has left
//                       the first one, axi_rst at the next edge of axi_clk. Then
//                       the vector starts again (0: no second reset)
//   +reset_len=<n>      length of the second reset in clocks of its own clock (10),
//                       at least 2, with AXI4 = 1 at least 1
//   +reset_by_rst       AXI4 = 1: use rst for the second reset. The default is axi_rst.
//                       Either input must reset both sides.
//   +verbose            one line per picture
//   +drop_strobe=<n>    seeded fault: the memory loses one byte of write n (from 0)
//   +slverr=<n>         seeded fault: read burst n (from 0) is answered with
//                       SLVERR; AXI4 = 1 only
//
// Files of a vector:
//   .txt       numbers in text form. First: width height pictures qp. Then for
//              each picture: is_p frame_num idr_pic_id frame_gap set_cbr set_mean
//              set_p_target set_idr_target set_buf set_qp_min set_qp_max, and
//              the length of the picture in the stream in bytes. Append slice_rows
//              and refresh_rows, then optionally frame_drop, frame_chroma_qp_offset
//              and qp (0..63, defaults to the header value for each picture).
//              Other omitted values default to zero.
//   .yuv       input, planar 4:2:0, 8 bit: Y, Cb, Cr of each picture
//   .264       expected stream
//   .rec.yuv   expected reconstruction, same layout as the input
`timescale 1ns/1ps
`default_nettype none

package tb_h264_pkg;
    function automatic logic [31:0] mix(input logic [31:0] v);
        logic [31:0] x;
        x = (v ^ (v >> 16)) * 32'h45D9_F3B1;
        x = (x ^ (x >> 15)) * 32'h2C1B_3C6D;
        return x ^ (x >> 16);
    endfunction

    // Whether a channel pauses in a clock. It depends on seed, channel and clock
    // number only, so every simulator pauses in the same clocks: in `percent` of
    // the single clocks and in percent / 8 of the blocks of 64 clocks.
    function automatic bit stalled(input int seed, input int percent, input int channel,
                                   input longint clock);
        logic [31:0] key, single, block;
        key    = mix(32'(seed * 64 + channel));
        single = mix(32'(clock) ^ key) % 100;
        block  = mix(32'(clock >> 6) ^ ~key) % 100;
        return single < 32'(percent) || block < 32'(percent / 8);
    endfunction
endpackage

// ---------------------------------------------------------------------------
// Memory with the five channels of an AXI4 slave, for single-beat writes. The
// native port uses the same channels on clk. Its timing is the least a memory
// must guarantee: a read returns what was stored when its address was accepted,
// and a write is stored when its response is given.
// ---------------------------------------------------------------------------
module tb_memory #(
    parameter logic [27:0] BASE0 = 28'd0,
    parameter logic [27:0] BASE1 = 28'd0,
    parameter int          BANK_BYTES = 16
) (
    input  wire          clk,
    input  wire          rst,
    input  wire          aw_valid,
    output logic         aw_ready,
    input  wire [27:0]   aw_addr,
    input  wire [7:0]    aw_len,
    input  wire          w_valid,
    output logic         w_ready,
    input  wire [127:0]  w_data,
    input  wire [15:0]   w_strb,
    input  wire          w_last,
    output logic         b_valid,
    input  wire          b_ready,
    input  wire          ar_valid,
    output logic         ar_ready,
    input  wire [27:0]   ar_addr,
    input  wire [7:0]    ar_len,
    output logic         r_valid,
    input  wire          r_ready,
    output logic [127:0] r_data,
    output logic [1:0]   r_resp,
    output logic         r_last
);
    import tb_h264_pkg::*;
    localparam int WORDS = ((BASE0 > BASE1 ? int'(BASE0) : int'(BASE1)) + BANK_BYTES) / 16;
    localparam int WQ = 16;                 // queued writes
    localparam int RQ = 64;                 // queued read beats

    logic [127:0] mem [0:WORDS-1];
    // The bytes written since the bench last asked for their bank.
    logic [15:0]  written [0:WORDS-1];
    bit           any_written = 1'b0;

    // accepted addresses, accepted data, and pairs of both waiting for the response
    logic [27:0]  aq_addr [0:WQ-1];
    logic [127:0] dq_data [0:WQ-1];
    logic [15:0]  dq_strb [0:WQ-1];
    longint       pq_due  [0:WQ-1];
    int aq_wr, dq_wr, pq_wr, pq_rd;         // free-running, modulo WQ in use
    // read beats waiting for delivery
    logic [127:0] rq_data [0:RQ-1];
    logic [1:0]   rq_resp [0:RQ-1];
    logic         rq_last [0:RQ-1];
    longint       rq_due  [0:RQ-1];
    int rq_wr, rq_rd;

    int lat, stall, seed, drop_strobe, slverr;
    longint clock = 0;
    longint writes = 0, bursts = 0;         // since the last reset

    initial begin
        if (!$value$plusargs("lat=%d", lat)) lat = 20;
        if (!$value$plusargs("stall=%d", stall)) stall = 25;
        if (!$value$plusargs("seed=%d", seed)) seed = 1;
        if (!$value$plusargs("drop_strobe=%d", drop_strobe)) drop_strobe = -1;
        if (!$value$plusargs("slverr=%d", slverr)) slverr = -1;
        for (int i = 0; i < WORDS; i++) begin
            mem[i] = {4{32'hDEAD_BEEF}};
            written[i] = '0;
        end
    end

    // The first byte of a bank that has not been written since the last call for
    // it, or -1. A lost write is seen also if the byte had the right value before.
    function automatic int not_written(input int base);
        not_written = -1;
        for (int i = BANK_BYTES - 1; i >= 0; i--)
            if (!written[(base + i) / 16][i % 16]) not_written = i;
        for (int i = 0; i < BANK_BYTES / 16; i++) written[base / 16 + i] = '0;
    endfunction

    // The whole burst lies in one of the two picture banks and in one 4 KiB page.
    function automatic bit legal(input logic [27:0] addr, input logic [7:0] len);
        int a, n, b0, b1;
        a = int'(addr); n = 16 * (int'(len) + 1); b0 = int'(BASE0); b1 = int'(BASE1);
        return a % 16 == 0 && n <= 256 && a % 4096 + n <= 4096 &&
               ((a >= b0 && a + n <= b0 + BANK_BYTES) || (a >= b1 && a + n <= b1 + BANK_BYTES));
    endfunction

    always @(posedge clk) begin
        clock <= clock + 1;
        if (rst) begin
            aw_ready <= 1'b0; w_ready <= 1'b0; ar_ready <= 1'b0;
            b_valid <= 1'b0; r_valid <= 1'b0; r_last <= 1'b0; r_resp <= 2'b00;
            aq_wr = 0; dq_wr = 0; pq_wr = 0; pq_rd = 0; rq_wr = 0; rq_rd = 0;
            writes = 0; bursts = 0;
            if (any_written) for (int i = 0; i < WORDS; i++) written[i] = '0;
            any_written = 1'b0;
        end else begin
            if ($isunknown({aw_valid, w_valid, b_ready, ar_valid, r_ready}) ||
                (aw_valid && $isunknown({aw_addr, aw_len})) ||
                (w_valid && $isunknown({w_strb, w_last})) ||
                (ar_valid && $isunknown({ar_addr, ar_len})))
                tb_h264_enc_720p.fail("unknown value on the memory port");
            if (aw_valid && aw_ready) begin
                if (!legal(aw_addr, aw_len) || aw_len != 8'd0)
                    tb_h264_enc_720p.fail($sformatf("write address %h, length %0d", aw_addr, aw_len));
                aq_addr[aq_wr % WQ] = aw_addr;
                aq_wr++;
            end
            if (w_valid && w_ready) begin
                if (w_last !== 1'b1) tb_h264_enc_720p.fail("write beat without its last flag");
                dq_data[dq_wr % WQ] = w_data;
                dq_strb[dq_wr % WQ] = w_strb;
                dq_wr++;
            end
            if (pq_wr < aq_wr && pq_wr < dq_wr) begin
                pq_due[pq_wr % WQ] = clock + longint'(lat);
                pq_wr++;
            end
            if (!b_valid || b_ready) begin
                b_valid <= 1'b0;
                if (pq_rd < pq_wr && clock >= pq_due[pq_rd % WQ] && !stalled(seed, stall, 5, clock)) begin
                    logic [15:0] strb;
                    int at;
                    strb = dq_strb[pq_rd % WQ];
                    at = int'(aq_addr[pq_rd % WQ]) / 16;
                    if (writes == longint'(drop_strobe)) strb = strb & (strb - 16'd1);
                    for (int i = 0; i < 16; i++)
                        if (strb[i]) mem[at][8*i +: 8] = dq_data[pq_rd % WQ][8*i +: 8];
                    written[at] = written[at] | strb;
                    any_written = 1'b1;
                    b_valid <= 1'b1;
                    writes++;
                    pq_rd++;
                end
            end
            if (ar_valid && ar_ready) begin
                if (!legal(ar_addr, ar_len))
                    tb_h264_enc_720p.fail($sformatf("read address %h, length %0d", ar_addr, ar_len));
                for (int i = 0; i <= int'(ar_len); i++) begin
                    rq_data[rq_wr % RQ] = mem[int'(ar_addr) / 16 + i];
                    rq_resp[rq_wr % RQ] = (bursts == longint'(slverr)) ? 2'b10 : 2'b00;
                    rq_last[rq_wr % RQ] = i == int'(ar_len);
                    rq_due[rq_wr % RQ]  = clock + longint'(lat);
                    rq_wr++;
                end
                bursts++;
            end
            if (!r_valid || r_ready) begin
                r_valid <= 1'b0; r_last <= 1'b0; r_data <= {4{32'hBAD0_BAD0}};
                if (rq_rd < rq_wr && clock >= rq_due[rq_rd % RQ] && !stalled(seed, stall, 7, clock)) begin
                    r_valid <= 1'b1;
                    r_data  <= rq_data[rq_rd % RQ];
                    r_resp  <= rq_resp[rq_rd % RQ];
                    r_last  <= rq_last[rq_rd % RQ];
                    rq_rd++;
                end
            end
            aw_ready <= aq_wr - pq_rd < WQ - 1 && !stalled(seed, stall, 3, clock);
            w_ready  <= dq_wr - pq_rd < WQ - 1 && !stalled(seed, stall, 4, clock);
            ar_ready <= rq_wr - rq_rd <= RQ - 32 && !stalled(seed, stall, 6, clock);
        end
    end
endmodule

// ---------------------------------------------------------------------------
// Handshake rule for a channel the encoder drives: valid and payload are held
// until ready.
// ---------------------------------------------------------------------------
module tb_hold_check #(
    parameter int    WIDTH = 1,
    parameter string NAME  = ""
) (
    input wire             clk,
    input wire             rst,
    input wire             valid,
    input wire             ready,
    input wire [WIDTH-1:0] payload
);
    logic held = 1'b0;
    logic [WIDTH-1:0] last;
    always @(posedge clk) begin
        if (!rst && held && (valid !== 1'b1 || payload !== last))
            tb_h264_enc_720p.fail({NAME, " changed before it was accepted"});
        held <= !rst && valid && !ready;
        last <= payload;
    end
endmodule

// ---------------------------------------------------------------------------
module tb_h264_enc_720p;
    import tb_h264_pkg::*;
    parameter int W_MBS = 8;                // picture width / 16
    parameter int H_MBS = 5;                // picture height / 16
    parameter bit AXI4  = 1'b0;             // 1: h264_enc_720p_axi4
    localparam logic [27:0] PIC0_BASE = 28'h000_0000;
    localparam logic [27:0] PIC1_BASE = 28'h020_0000;
    localparam int W = 16 * W_MBS, H = 16 * H_MBS;
    localparam int PIC_BYTES = W * H * 3 / 2;
    localparam int MAX_PICTURES = 1024;

    // The numbers of one picture in the .txt file.
    localparam int IS_P = 0, FRAME_NUM = 1, IDR_PIC_ID = 2, GAP = 3, CBR = 4, MEAN = 5,
                   P_TARGET = 6, IDR_TARGET = 7, BUFFER = 8, QP_MIN = 9, QP_MAX = 10,
                   BYTES = 11, SLICE_ROWS = 12, REFRESH_ROWS = 13, DROP = 14, OFFSET = 15, PIC_QP = 16, FIELDS = 17;

    // ------------------------------------------------------------ clocks, reset
    logic clk = 1'b0, axi_clk = 1'b0;
    real  clk_half, axi_half;               // half periods in ns
    bit   options_read = 1'b0;              // the clocks start then
    initial begin wait (options_read); forever #(clk_half) clk = ~clk; end
    initial begin wait (options_read); forever #(axi_half) axi_clk = ~axi_clk; end
    // Raised before the clocks start: the asynchronous resets of the AXI4 variant need the edge.
    logic rst = 1'b0, axi_rst = 1'b0;
    // The bench starts its vector again after either reset. It takes them as they
    // come, because a pulse of axi_rst can be shorter than a clk period, and
    // leaves reset a few clocks after the encoder.
    logic [3:0] rst_seen = '1;
    always @(posedge clk or posedge rst or posedge axi_rst)
        if (rst || axi_rst) rst_seen <= '1;
        else rst_seen <= {rst_seen[2:0], 1'b0};
    wire tb_rst = |rst_seen;
    // Resets that the bench has seen after the first one.
    int restarts = 0;
    bit was_running = 1'b0;
    always @(posedge clk) begin
        if (tb_rst && was_running) restarts++;
        was_running = !tb_rst;
    end

    longint clock = 0;
    always @(posedge clk) clock <= clock + 1;

    // --------------------------------------------------------- options and files
    string vec;
    int stall, seed, lat;
    longint timeout, reset_at, reset_len;
    bit verbose, reset_by_rst, ended = 1'b0;
    int fd_txt, fd_yuv, fd_264, fd_rec;
    int width, height, pictures = 0, qp_value;
    int pic [0:MAX_PICTURES-1][0:FIELDS-1];

    task automatic fail(input string why);
        if (!ended) begin
            ended = 1'b1;
            $display("TEST FAIL %s: %s (clock %0d)", vec, why, clock);
            $fatal(1, "test failed");
        end
    endtask

    // Read whole decimal fields. A partial $sscanf can hide trailing text and
    // Vivado's simulator can write variables for which the line has no value.
    task automatic read_options(input int picture, input string line);
        int field, value, digits;
        bit negative;
        byte ch;
        field = SLICE_ROWS;
        digits = 0;
        negative = 0;
        value = 0;
        for (int j = 0; j <= line.len(); j++) begin
            if (j == line.len()) ch = " ";
            else ch = line[j];
            if (ch == " " || (ch >= 9 && ch <= 13)) begin
                if (digits > 0) begin
                    if (field == FIELDS) fail("too many optional fields in the .txt file");
                    pic[picture][field] = negative ? -value : value;
                    field++;
                    digits = 0;
                    negative = 0;
                    value = 0;
                end
            end else if (ch >= "0" && ch <= "9") begin
                value = 10 * value + int'(ch) - 48;
                if (value > 1023) fail("optional field outside -1023..1023 in the .txt file");
                digits++;
            end else if ((ch == "-" || ch == "+") && digits == 0) begin
                if (j + 1 >= line.len() || line[j+1] < "0" || line[j+1] > "9")
                    fail("expected digits after a sign in the .txt file");
                negative = ch == "-";
            end else fail("expected whole numbers in the optional fields of the .txt file");
        end
        if (field == REFRESH_ROWS) fail("frame_slice_rows without refresh_rows in the .txt file");
        for (int j = field; j < FIELDS; j++) pic[picture][j] = j == PIC_QP ? qp_value : 0;
    endtask

    initial begin
        real clk_ns, axi_ns, slow;
        string extra;
        int slices, refresh, drop, offset, picture_qp;
        vec = "";
        verbose = $test$plusargs("verbose") != 0;
        reset_by_rst = !AXI4 || $test$plusargs("reset_by_rst") != 0;
        if (!$value$plusargs("clk_ns=%f", clk_ns)) clk_ns = 10.0;
        if (!$value$plusargs("axi_ns=%f", axi_ns)) axi_ns = 7.7;
        if (!$value$plusargs("reset_len=%d", reset_len)) reset_len = 10;
        if (!$value$plusargs("stall=%d", stall)) stall = 25;
        if (!$value$plusargs("seed=%d", seed)) seed = 1;
        if (!$value$plusargs("lat=%d", lat)) lat = 20;
        if (!$value$plusargs("reset_at=%d", reset_at)) reset_at = 0;
        if (!$value$plusargs("vec=%s", vec)) fail("+vec=<path> is missing");
        if (lat < 0) fail("+lat must not be negative");
        if (stall < 0 || stall > 90) fail("+stall must be 0 to 90");
        if (!(clk_ns >= 1.0 && clk_ns <= 1000.0 && axi_ns >= 1.0 && axi_ns <= 1000.0))    // also for not-a-number
            fail("+clk_ns and +axi_ns must be 1 to 1000");
        if (reset_at < 0) fail("+reset_at must not be negative");
        if (reset_len < (AXI4 ? 1 : 2)) fail($sformatf("+reset_len must be at least %0d", AXI4 ? 1 : 2));
        clk_half = clk_ns / 2.0;
        axi_half = axi_ns / 2.0;
        fd_txt = $fopen({vec, ".txt"}, "r");
        fd_yuv = $fopen({vec, ".yuv"}, "rb");
        fd_264 = $fopen({vec, ".264"}, "rb");
        fd_rec = $fopen({vec, ".rec.yuv"}, "rb");
        if (fd_txt == 0) fail("cannot open the .txt file");
        if (fd_yuv == 0) fail("cannot open the .yuv file");
        if (fd_264 == 0) fail("cannot open the .264 file");
        if (fd_rec == 0) fail("cannot open the .rec.yuv file");
        if ($fscanf(fd_txt, "%d %d %d %d", width, height, pictures, qp_value) != 4)
            fail("the .txt file has no header");
        if (qp_value < 0 || qp_value > 63) fail("expected header qp in 0..63");
        if (width != W || height != H)
            fail($sformatf("the vector is %0dx%0d, the bench is built for %0dx%0d", width, height, W, H));
        if (pictures < 1 || pictures > MAX_PICTURES) fail("unsupported number of pictures");
        for (int i = 0; i < pictures; i++) begin
            for (int j = 0; j <= BYTES; j++)
                if ($fscanf(fd_txt, "%d", pic[i][j]) != 1) fail("the .txt file is too short");
            if ($fgets(extra, fd_txt) == 0) extra = "";
            read_options(i, extra);
            slices = pic[i][SLICE_ROWS];
            refresh = pic[i][REFRESH_ROWS];
            drop = pic[i][DROP];
            offset = pic[i][OFFSET];
            picture_qp = pic[i][PIC_QP];
            if (picture_qp < 0 || picture_qp > 63) fail("expected picture qp in 0..63");
            if (i > 0 && pic[i][IS_P] != 0 && picture_qp != pic[i-1][PIC_QP])
                fail("qp change at a P picture");
            if (offset < -16 || offset > 15) fail("expected frame_chroma_qp_offset in -16..15");
            if (slices < 0 || slices > 1023 || refresh < 0 || refresh > 1023)
                fail("expected two row counts in 0..1023");
            if (drop < 0 || drop > 1) fail("expected frame_drop in 0..1");
        end
        slow = AXI4 && axi_ns > clk_ns ? axi_ns / clk_ns : 1.0;     // a slower memory clock stretches everything
        if (!$value$plusargs("timeout=%d", timeout))
            timeout = longint'(200_000.0 + real'(reset_at)
                               + slow * (real'(reset_len) + (8_000.0 * real'(W_MBS * H_MBS) + 2.0) * real'(pictures)));
        #1 rst <= 1'b1;
        axi_rst <= 1'b1;
        #1 options_read = 1'b1;
        repeat (10) @(posedge clk);
        rst <= 1'b0;
        @(posedge axi_clk);
        axi_rst <= 1'b0;
        if (reset_at > 0) begin
            do begin @(posedge clk); end while (tb_rst);    // the first reset is over for the bench too
            for (longint n = 0; n < reset_at; n++) @(posedge clk);
            if (reset_by_rst) begin
                rst <= 1'b1;
                if (verbose) $display("second reset at clock %0d", clock);
                for (longint n = 0; n < reset_len; n++) @(posedge clk);
                rst <= 1'b0;
            end else begin
                @(posedge axi_clk) axi_rst <= 1'b1;
                if (verbose) $display("second reset at clock %0d", clock);
                for (longint n = 0; n < reset_len; n++) @(posedge axi_clk);
                axi_rst <= 1'b0;
            end
        end
    end

    // --------------------------------------------------------- encoder and memory
    logic         frame_start, frame_is_p, set_cbr;
    wire          frame_ready;
    logic [3:0]   frame_num, idr_pic_id;
    logic [7:0]   frame_gap;
    logic [9:0]   frame_slice_rows, frame_refresh_rows;
    logic         frame_drop;
    logic signed [4:0] frame_chroma_qp_offset;
    logic [23:0]  set_mean, set_p_target, set_idr_target, set_buf;
    logic [5:0]   set_qp_min, set_qp_max;
    logic [5:0]   qp;
    logic         s_tvalid, s_tuser, s_tlast;
    wire          s_tready;
    logic [15:0]  s_tdata;
    wire          m_tvalid, m_tlast;
    logic         m_tready;
    wire  [7:0]   m_tdata;
    wire          picture_done, picture_cycles_valid, axi_fault;
    wire  [15:0]  commit_count;
    wire  [23:0]  picture_cycles, st_pic_bytes;
    wire  [7:0]   fault_vec;

    wire          mem_clk, mem_rst;
    wire          aw_valid, aw_ready, w_valid, w_ready, w_last, b_valid, b_ready;
    wire          ar_valid, ar_ready, r_valid, r_ready, r_last;
    wire  [27:0]  aw_addr, ar_addr;
    wire  [7:0]   aw_len, ar_len;
    wire  [127:0] w_data, r_data;
    wire  [15:0]  w_strb;
    wire  [1:0]   r_resp;

    tb_memory #(.BASE0(PIC0_BASE), .BASE1(PIC1_BASE), .BANK_BYTES(PIC_BYTES)) u_mem (
        .clk(mem_clk), .rst(mem_rst),
        .aw_valid(aw_valid), .aw_ready(aw_ready), .aw_addr(aw_addr), .aw_len(aw_len),
        .w_valid(w_valid), .w_ready(w_ready), .w_data(w_data), .w_strb(w_strb), .w_last(w_last),
        .b_valid(b_valid), .b_ready(b_ready),
        .ar_valid(ar_valid), .ar_ready(ar_ready), .ar_addr(ar_addr), .ar_len(ar_len),
        .r_valid(r_valid), .r_ready(r_ready), .r_data(r_data), .r_resp(r_resp), .r_last(r_last));

    if (AXI4) begin : g_axi4
        wire [3:0] awid, arid;
        wire [2:0] awsize, arsize;
        wire [1:0] awburst, arburst;
        assign mem_clk = axi_clk;
        // The user guide asks for a reset of the memory side with either reset.
        logic mem_reset = 1'b1;
        always @(posedge axi_clk or posedge rst or posedge axi_rst) mem_reset <= rst || axi_rst;
        assign mem_rst = mem_reset;
        h264_enc_720p_axi4 #(
            .W_MBS(W_MBS), .H_MBS(H_MBS), .PIC0_BASE(PIC0_BASE), .PIC1_BASE(PIC1_BASE)
        ) dut (
            .clk(clk), .rst(rst), .axi_clk(axi_clk), .axi_rst(axi_rst),
            .frame_start(frame_start), .frame_ready(frame_ready), .frame_is_p(frame_is_p),
            .frame_num(frame_num), .idr_pic_id(idr_pic_id), .qp(qp),
            .frame_slice_rows(frame_slice_rows), .frame_refresh_rows(frame_refresh_rows), .frame_drop(frame_drop),
            .frame_chroma_qp_offset(frame_chroma_qp_offset),
            .frame_gap(frame_gap), .set_cbr(set_cbr), .set_mean(set_mean),
            .set_p_target(set_p_target), .set_idr_target(set_idr_target), .set_buf(set_buf),
            .set_qp_min(set_qp_min), .set_qp_max(set_qp_max), .rc_reset(1'b0), .st_clear(1'b0),
            .s_tvalid(s_tvalid), .s_tready(s_tready), .s_tdata(s_tdata),
            .s_tuser(s_tuser), .s_tlast(s_tlast),
            .m_tvalid(m_tvalid), .m_tready(m_tready), .m_tdata(m_tdata), .m_tlast(m_tlast),
            .picture_done(picture_done), .commit_count(commit_count),
            .picture_cycles(picture_cycles), .picture_cycles_valid(picture_cycles_valid),
            .boundary_cycles(), .boundary_cycles_valid(), .max_mb_cycles(),
            .fault_vec(fault_vec), .axi_fault(axi_fault),
            .st_f(), .st_f_hwm(), .st_pic_bytes(st_pic_bytes), .st_target(), .st_start_qp(),
            .st_qp_lo(), .st_qp_hi(), .st_rows_at_max(), .st_guard(), .st_overflow(),
            .m_axi_awid(awid), .m_axi_awaddr(aw_addr), .m_axi_awlen(aw_len),
            .m_axi_awsize(awsize), .m_axi_awburst(awburst), .m_axi_awlock(), .m_axi_awcache(),
            .m_axi_awprot(), .m_axi_awqos(), .m_axi_awvalid(aw_valid), .m_axi_awready(aw_ready),
            .m_axi_wdata(w_data), .m_axi_wstrb(w_strb), .m_axi_wlast(w_last),
            .m_axi_wvalid(w_valid), .m_axi_wready(w_ready),
            .m_axi_bid(4'd0), .m_axi_bresp(2'b00), .m_axi_bvalid(b_valid), .m_axi_bready(b_ready),
            .m_axi_arid(arid), .m_axi_araddr(ar_addr), .m_axi_arlen(ar_len),
            .m_axi_arsize(arsize), .m_axi_arburst(arburst), .m_axi_arlock(), .m_axi_arcache(),
            .m_axi_arprot(), .m_axi_arqos(), .m_axi_arvalid(ar_valid), .m_axi_arready(ar_ready),
            .m_axi_rid(4'd0), .m_axi_rdata(r_data), .m_axi_rresp(r_resp), .m_axi_rlast(r_last),
            .m_axi_rvalid(r_valid), .m_axi_rready(r_ready));
        always @(posedge axi_clk) if (!mem_rst) begin
            if (aw_valid && (awsize !== 3'd4 || awburst !== 2'b01 || awid !== 4'd0))
                fail("write burst of the wrong kind");
            if (ar_valid && (arsize !== 3'd4 || arburst !== 2'b01 || arid !== 4'd0))
                fail("read burst of the wrong kind");
        end
        always @(posedge clk)
            if ((rst || axi_rst) && (frame_ready !== 1'b0 || s_tready !== 1'b0)) fail("ready during reset");
        tb_hold_check #(.WIDTH(36), .NAME("m_axi_aw")) u_hold_aw (
            .clk(axi_clk), .rst(mem_rst), .valid(aw_valid), .ready(aw_ready), .payload({aw_addr, aw_len}));
        tb_hold_check #(.WIDTH(145), .NAME("m_axi_w")) u_hold_w (
            .clk(axi_clk), .rst(mem_rst), .valid(w_valid), .ready(w_ready), .payload({w_last, w_strb, w_data}));
        tb_hold_check #(.WIDTH(36), .NAME("m_axi_ar")) u_hold_ar (
            .clk(axi_clk), .rst(mem_rst), .valid(ar_valid), .ready(ar_ready), .payload({ar_addr, ar_len}));
    end else begin : g_native
        wire        cmd_valid, cmd_we;
        wire        cmd_ready = aw_ready && ar_ready;
        wire [27:0] cmd_addr;
        wire [7:0]  cmd_len;
        assign mem_clk  = clk;
        assign mem_rst  = rst;
        assign aw_valid = cmd_valid && cmd_ready && cmd_we;
        assign ar_valid = cmd_valid && cmd_ready && !cmd_we;
        assign aw_addr  = cmd_addr;
        assign ar_addr  = cmd_addr;
        assign aw_len   = cmd_len;
        assign ar_len   = cmd_len;
        assign b_ready  = 1'b1;
        assign axi_fault = 1'b0;
        h264_enc_720p #(
            .W_MBS(W_MBS), .H_MBS(H_MBS), .PIC0_BASE(PIC0_BASE), .PIC1_BASE(PIC1_BASE)
        ) dut (
            .clk(clk), .rst(rst),
            .frame_start(frame_start), .frame_ready(frame_ready), .frame_is_p(frame_is_p),
            .frame_num(frame_num), .idr_pic_id(idr_pic_id), .qp(qp),
            .frame_slice_rows(frame_slice_rows), .frame_refresh_rows(frame_refresh_rows), .frame_drop(frame_drop),
            .frame_chroma_qp_offset(frame_chroma_qp_offset),
            .frame_gap(frame_gap), .set_cbr(set_cbr), .set_mean(set_mean),
            .set_p_target(set_p_target), .set_idr_target(set_idr_target), .set_buf(set_buf),
            .set_qp_min(set_qp_min), .set_qp_max(set_qp_max), .rc_reset(1'b0), .st_clear(1'b0),
            .s_tvalid(s_tvalid), .s_tready(s_tready), .s_tdata(s_tdata),
            .s_tuser(s_tuser), .s_tlast(s_tlast),
            .m_tvalid(m_tvalid), .m_tready(m_tready), .m_tdata(m_tdata), .m_tlast(m_tlast),
            .mem_cmd_valid(cmd_valid), .mem_cmd_ready(cmd_ready), .mem_cmd_we(cmd_we),
            .mem_cmd_addr(cmd_addr), .mem_cmd_len(cmd_len),
            .mem_wdata_valid(w_valid), .mem_wdata_ready(w_ready), .mem_wdata(w_data),
            .mem_wstrb(w_strb), .mem_wlast(w_last), .mem_wresp_valid(b_valid),
            .mem_rdata_valid(r_valid), .mem_rdata_ready(r_ready), .mem_rdata(r_data),
            .mem_rlast(r_last),
            .picture_done(picture_done), .commit_count(commit_count),
            .picture_cycles(picture_cycles), .picture_cycles_valid(picture_cycles_valid),
            .boundary_cycles(), .boundary_cycles_valid(), .max_mb_cycles(),
            .fault_vec(fault_vec),
            .st_f(), .st_f_hwm(), .st_pic_bytes(st_pic_bytes), .st_target(), .st_start_qp(),
            .st_qp_lo(), .st_qp_hi(), .st_rows_at_max(), .st_guard(), .st_overflow());
        // The memory sees a command only when it is ready; here also before that.
        // Write data never comes before its command has been accepted, and no other
        // command comes before the last data of a write.
        int writes;                         // accepted, last data not yet transferred
        always @(posedge clk) begin
            if (rst) writes = 0;
            else begin
                if ($isunknown(cmd_valid) || (cmd_valid && $isunknown({cmd_we, cmd_addr, cmd_len})))
                    fail("unknown value on the memory command");
                if (w_valid && writes == 0) fail("write data before its command");
                if (cmd_valid && writes != 0) fail("a command before the last data of a write");
                if (w_valid && w_ready && w_last) writes--;
                if (aw_valid) writes++;
            end
        end
        tb_hold_check #(.WIDTH(37), .NAME("mem_cmd")) u_hold_cmd (
            .clk(clk), .rst(rst), .valid(cmd_valid), .ready(cmd_ready),
            .payload({cmd_we, cmd_addr, cmd_len}));
        tb_hold_check #(.WIDTH(145), .NAME("mem_wdata")) u_hold_w (
            .clk(clk), .rst(rst), .valid(w_valid), .ready(w_ready), .payload({w_last, w_strb, w_data}));
    end
    tb_hold_check #(.WIDTH(9), .NAME("m_tdata")) u_hold_m (
        .clk(clk), .rst(tb_rst), .valid(m_tvalid), .ready(m_tready), .payload({m_tlast, m_tdata}));

    // ------------------------------------------------------------ picture requests
    // The fields are valid with frame_start only and all ones otherwise.
    int c_pic, o_pic, d_pic;
    // Sample both counters after the stream and memory checks at the rising edge.
    int complete;
    always @(negedge clk) complete = o_pic < d_pic ? o_pic : d_pic;

    always @(posedge clk) begin
        if (tb_rst || (frame_start && frame_ready)) begin
            frame_start <= 1'b0;
            {frame_slice_rows, frame_refresh_rows, frame_drop, frame_chroma_qp_offset} <= '1;
            {frame_is_p, set_cbr, frame_num, idr_pic_id, frame_gap} <= '1;
            {set_mean, set_p_target, set_idr_target, set_buf, set_qp_min, set_qp_max} <= '1;
        end
        if (tb_rst) begin
            c_pic = 0;
            qp <= qp_value[5:0];
        end else if (c_pic < pictures && pic[c_pic][PIC_QP][5:0] != qp) begin
            // Both interfaces register qp. Give it a rising edge before the request handshake.
            if (complete == c_pic) qp <= pic[c_pic][PIC_QP][5:0];
        end
        else if ((!frame_start || frame_ready) && c_pic < pictures && !stalled(seed, stall, 0, clock)) begin
            frame_start    <= 1'b1;
            frame_is_p     <= 1'(pic[c_pic][IS_P]);
            frame_num      <= 4'(pic[c_pic][FRAME_NUM]);
            idr_pic_id     <= 4'(pic[c_pic][IDR_PIC_ID]);
            frame_slice_rows <= 10'(pic[c_pic][SLICE_ROWS]);
            frame_refresh_rows <= 10'(pic[c_pic][REFRESH_ROWS]);
            frame_drop <= pic[c_pic][DROP][0];
            frame_chroma_qp_offset <= pic[c_pic][OFFSET][4:0];
            frame_gap      <= 8'(pic[c_pic][GAP]);
            set_cbr        <= 1'(pic[c_pic][CBR]);
            set_mean       <= 24'(pic[c_pic][MEAN]);
            set_p_target   <= 24'(pic[c_pic][P_TARGET]);
            set_idr_target <= 24'(pic[c_pic][IDR_TARGET]);
            set_buf        <= 24'(pic[c_pic][BUFFER]);
            set_qp_min     <= 6'(pic[c_pic][QP_MIN]);
            set_qp_max     <= 6'(pic[c_pic][QP_MAX]);
            c_pic++;
        end
    end

    // ------------------------------------------------------------------- video in
    // Lines in the order Y 2k, CbCr k, Y 2k+1 for k = 0 .. H/2-1, W/2 beats each.
    logic [7:0] src [0:PIC_BYTES-1];
    int v_pic, v_pair, v_line, v_beat;
    always @(posedge clk) begin
        if (tb_rst) begin
            s_tvalid <= 1'b0;
            v_pic = 0; v_pair = 0; v_line = 0; v_beat = 0;
            if (fd_yuv != 0) void'($rewind(fd_yuv));
        end else if (!s_tvalid || s_tready) begin
            s_tvalid <= 1'b0; s_tdata <= 16'hA5A5; s_tuser <= 1'b1; s_tlast <= 1'b1;
            if (v_pic < pictures && !stalled(seed, stall, 1, clock)) begin
                int at;
                if (v_pair == 0 && v_line == 0 && v_beat == 0 && $fread(src, fd_yuv) != PIC_BYTES)
                    fail("the .yuv file is too short");
                s_tvalid <= 1'b1;
                s_tuser  <= v_pair == 0 && v_line == 0 && v_beat == 0;
                s_tlast  <= v_beat == W/2 - 1;
                if (v_line == 1) begin
                    at = W * H + v_pair * (W/2) + v_beat;
                    s_tdata <= {src[at + W*H/4], src[at]};
                end else begin
                    at = (2 * v_pair + v_line / 2) * W + 2 * v_beat;
                    s_tdata <= {src[at + 1], src[at]};
                end
                v_beat++;
                if (v_beat == W/2) begin v_beat = 0; v_line++; end
                if (v_line == 3)   begin v_line = 0; v_pair++; end
                if (v_pair == H/2) begin v_pair = 0; v_pic++;  end
            end
        end
    end

    // What the encoder has taken, for the check at the end.
    int took_requests, took_beats;
    always @(posedge clk)
        if (tb_rst) begin
            took_requests = 0; took_beats = 0;
        end else begin
            if (frame_start && frame_ready) took_requests++;
            if (s_tvalid && s_tready) took_beats++;
        end

    // Nothing unknown where a user samples it. Only simulators with four states
    // can see this.
    always @(posedge clk)
        if (!tb_rst && ($isunknown({frame_ready, s_tready, m_tvalid, picture_done, commit_count,
                                    picture_cycles_valid, fault_vec, axi_fault}) ||
                        (m_tvalid && $isunknown({m_tdata, m_tlast})) ||
                        (picture_cycles_valid && $isunknown(picture_cycles))))
            fail("unknown value on an output");

    // ---------------------------------------------------------------- byte stream
    int o_byte;
    longint o_total;
    always @(posedge clk) begin
        if (tb_rst) begin
            m_tready <= 1'b0;
            o_pic = 0; o_byte = 0; o_total = 0;
            if (fd_264 != 0) void'($rewind(fd_264));
        end else begin
            m_tready <= !stalled(seed, stall, 2, clock);
            if (m_tvalid && o_pic >= pictures) fail("output after the last picture");
            else if (m_tvalid && m_tready) begin
                int want;
                want = $fgetc(fd_264);
                if (want < 0) fail("the .264 file is too short");
                else if (m_tdata !== 8'(want))
                    fail($sformatf("picture %0d, byte %0d of the stream is %h, expected %h",
                                   o_pic, o_total, m_tdata, 8'(want)));
                o_byte++;
                o_total++;
                if (m_tlast !== (o_byte == pic[o_pic][BYTES]))
                    fail($sformatf("picture %0d: m_tlast is %b at byte %0d of %0d",
                                   o_pic, m_tlast, o_byte, pic[o_pic][BYTES]));
                if (m_tlast) begin o_pic++; o_byte = 0; end
            end
        end
    end

    // ------------------------------------------------------------- reconstruction
    // One clock after each picture_done the encoder tells the low 24 bits of the
    // picture's duration: from the clock that takes its first beat to picture_done.
    logic [7:0] rec [0:PIC_BYTES-1];
    longint first_beat [0:MAX_PICTURES-1];  // clock numbers
    longint duration, slowest;
    bit     duration_due;
    int     started;
    always @(posedge clk) begin
        if (tb_rst) begin
            d_pic = 0; slowest = 0; started = 0; duration_due = 1'b0;
            if (fd_rec != 0) void'($rewind(fd_rec));
        end else begin
            if (picture_cycles_valid !== duration_due)
                fail("picture_cycles_valid is not high exactly one clock after picture_done");
            else if (duration_due && picture_cycles !== 24'(duration))
                fail($sformatf("picture_cycles is %0d, not %0d", picture_cycles, 24'(duration)));
            duration_due = 1'b0;
            if (s_tvalid && s_tready && s_tuser) begin
                first_beat[started % MAX_PICTURES] = clock;
                started++;
            end
            if (picture_done) begin
                int base, missing;
                base = d_pic % 2 == 0 ? int'(PIC0_BASE) : int'(PIC1_BASE);
                if (d_pic >= pictures) fail("picture_done after the last picture");
                else if (d_pic >= started) fail("picture_done before the first beat of its picture");
                else begin
                    duration = clock - first_beat[d_pic];
                    duration_due = 1'b1;
                    if (duration > slowest) slowest = duration;
                    if ($fread(rec, fd_rec) != PIC_BYTES) fail("the .rec.yuv file is too short");
                    else for (int i = 0; i < PIC_BYTES; i++)
                        if (u_mem.mem[(base + i) / 16][8 * (i % 16) +: 8] !== rec[i]) begin
                            fail($sformatf("picture %0d, byte %0d of the reconstruction is %h, expected %h",
                                           d_pic, i, u_mem.mem[(base + i) / 16][8 * (i % 16) +: 8], rec[i]));
                            break;
                        end
                end
                missing = u_mem.not_written(base);
                if (missing >= 0)
                    fail($sformatf("picture %0d, byte %0d of the reconstruction has not been written",
                                   d_pic, missing));
                d_pic++;
                if (verbose) $display("picture %0d of %0d: %0d clocks", d_pic, pictures, duration);
            end
        end
    end

    // --------------------------------------------------------------------- result
    // After the last picture nothing more may come for the time of a macroblock row.
    // At the falling edge all checks of the clock have been made, in any simulator.
    localparam int QUIET = 1000 * W_MBS;
    int tail;
    always @(negedge clk) begin
        if (clock > timeout && timeout > 0)
            fail($sformatf("no end; pictures requested %0d, sent %0d, coded %0d, in memory %0d",
                           c_pic, v_pic, o_pic, d_pic));
        if (tb_rst) tail = 0;
        else begin
            if (fault_vec !== 8'd0) fail($sformatf("fault_vec is %b", fault_vec));
            if (axi_fault !== 1'b0) fail("axi_fault is set");
            if (o_pic == pictures && d_pic == pictures) tail++;     // 1 in the clock that completed the last picture
            if (tail > QUIET && !ended) begin
                if ($fgetc(fd_264) >= 0) fail("the stream is shorter than the .264 file");
                if (took_requests != pictures) fail("a request has not been taken");
                if (took_beats != pictures * (PIC_BYTES / 2)) fail("a part of the video has not been taken");
                if (restarts != (reset_at > 0 ? 1 : 0)) fail("the pictures ended before the reset");
                if (commit_count !== 16'(pictures)) fail("commit_count is wrong");
                if (pic[pictures-1][CBR] != 0 && st_pic_bytes !== 24'(pic[pictures-1][BYTES]))
                    fail("st_pic_bytes is wrong");
                if (!ended) $display(
                    "TEST PASS %s: %0d pictures, %0d bytes, slowest picture %0d clocks (AXI4 %0d, lat %0d, \
stall %0d, seed %0d)",
                    vec, pictures, o_total, slowest, AXI4, lat, stall, seed);
                ended = 1'b1;
                $finish;
            end
        end
    end
endmodule
`default_nettype wire
