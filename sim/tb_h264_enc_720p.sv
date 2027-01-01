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
// W_MBS and H_MBS count whole macroblocks. CROP_BOTTOM is the number of
// lines omitted from the bottom of the picture (even, 0 to 14, default 0).
//
// Options. Give each one once: a simulator takes the first of two. Numbers have decimal digits,
// whole numbers at most 18 and a sign if needed, periods at most one point. The bench refuses other
// text and values outside these ranges.
//   +vec=<path>         the vector: path of its files without the extension
//   +line=<n>           clocks per luma line, up to 10^9 (0: random pauses). With a fixed
//                       pace, CbCr follows even luma lines immediately. The bench reports
//                       the longest wait from a line's due clock to its first transfer.
//   +max_wait=<n>       with +line: fail after a longer wait, 0 to 10^12 clocks (default: any)
//   +lines=<n>          lines per picture including blanking, up to 10^6 (default: picture
//                       height). Backpressure never shifts the schedule of later pictures.
//   +lat=<n>            wait clocks of the memory, 0 to 1000000 (20): an answer comes
//                       n + 1 clocks after its command and data at the earliest
//   +reads=<n>          reads that the memory takes at a time, 1 to 64 (64). After the last
//                       beat of one it takes the next one a clock later at the earliest
//   +writes=<n>         the same for write commands and their responses, 1 to 32 (32). With
//                       AXI4 = 1 data can come before the address and do not count
//   +stall=<n>          pauses, 0 to 90 (25): n percent of the single clocks and
//                       n / 8 percent of the blocks of 64 clocks, chosen independently
//                       for each channel. With AXI4 = 0 a write command waits for the
//                       write address channel and a read command for the other one
//   +seed=<n>           seed of the pauses, 32 bits with a sign (1)
//   +timeout=<n>        clocks after which the test fails, up to 10^12 (by picture size)
//   +clk_ns=<t>         period of clk in ns, 1 to 1000 (10.0)
//   +axi_ns=<t>         period of axi_clk in ns, 1 to 1000 (7.7)
//   +reset_at=<n>       a second reset, n clocks of clk after the bench has left
//                       the first one, axi_rst at the next edge of axi_clk. Then
//                       the vector starts again (0: no second reset, up to 10^12)
//   +reset_len=<n>      length of the second reset in clocks of its own clock (10),
//                       at least 2, with AXI4 = 1 at least 1, up to 10^9
//   +reset_by_rst       AXI4 = 1: use rst for the second reset. The default is axi_rst.
//                       Either input must reset both sides.
//   +verbose            one line per picture; at the end the numbers of writes, reads and
//                       read beats, and how many of them were in progress at a time
//   +drop_strobe=<n>    seeded fault: the memory loses one byte of write n, 0 to 2147483647
//   +slverr=<n>         seeded fault: read burst n, 0 to 2147483647, is answered with
//                       SLVERR; AXI4 = 1 only
//
// Files of a vector:
//   .txt       numbers in text form. First: width height pictures qp (visible size). Then for
//              each picture: is_p frame_num idr_pic_id frame_gap set_cbr set_mean
//              set_p_target set_idr_target set_buf set_qp_min set_qp_max, and
//              the length of the picture in the stream in bytes. Append slice_rows
//              and refresh_rows, then optionally frame_drop, frame_chroma_qp_offset
//              and qp (0..63, defaults to the header value for each picture).
//              Other omitted values default to zero.
//   .yuv       input, planar 4:2:0, 8 bit: Y, Cb, Cr of each picture without padding
//   .264       expected stream
//   .rec.yuv   expected reconstruction, planar Y, Cb, Cr with all coded lines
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
    localparam int WQ = 32;                 // queued writes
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

    // The options of the same names (write_limit: +writes). The bench sets them before the clocks start.
    int lat, reads, write_limit, stall, seed, drop_strobe, slverr;
    longint clock = 0;
    longint writes = 0, bursts = 0, beats = 0;      // since the last reset
    bit injected = 1'b0;                    // a seeded fault has happened since the last reset
    int open_writes = 0, open_reads = 0;    // accepted, response or last beat not yet taken
    int most_writes = 0, most_reads = 0;    // highest value of these

    initial begin
        for (int i = 0; i < WORDS; i++) begin
            mem[i] = {4{32'hDEAD_BEEF}};
            written[i] = '0;
        end
    end

    // No write in either bank since the last call of not_written for it, and none on its way.
    function automatic bit untouched();
        untouched = open_writes == 0 && dq_wr == pq_rd;
        for (int i = 0; i < WORDS; i++) if (written[i] != '0) untouched = 1'b0;
    endfunction

    // The first byte of a bank that has not been written since the last call for
    // it, or -1. A lost write is seen also if the byte had the right value before.
    function automatic int not_written(input int base);
        not_written = -1;
        for (int i = BANK_BYTES - 1; i >= 0; i--)
            if (!written[(base + i) / 16][i % 16]) not_written = i;
        for (int i = 0; i < BANK_BYTES / 16; i++) written[base / 16 + i] = '0;
    endfunction

    // One or two beats, all in one of the two picture banks and in one 4 KiB page.
    function automatic bit legal(input logic [27:0] addr, input logic [7:0] len);
        int a, n, b0, b1;
        a = int'(addr); n = 16 * (int'(len) + 1); b0 = int'(BASE0); b1 = int'(BASE1);
        return a % 16 == 0 && n <= 32 && a % 4096 + n <= 4096 &&
               ((a >= b0 && a + n <= b0 + BANK_BYTES) || (a >= b1 && a + n <= b1 + BANK_BYTES));
    endfunction

    always @(posedge clk) begin
        clock <= clock + 1;
        if (rst) begin
            aw_ready <= 1'b0; w_ready <= 1'b0; ar_ready <= 1'b0;
            b_valid <= 1'b0; r_valid <= 1'b0; r_last <= 1'b0; r_resp <= 2'b00;
            aq_wr = 0; dq_wr = 0; pq_wr = 0; pq_rd = 0; rq_wr = 0; rq_rd = 0;
            writes = 0; bursts = 0; beats = 0; open_writes = 0; open_reads = 0;
            injected = 1'b0;
            if (any_written) for (int i = 0; i < WORDS; i++) written[i] = '0;
            any_written = 1'b0;
        end else begin
            if ($isunknown({aw_valid, w_valid, b_ready, ar_valid, r_ready}) ||
                (aw_valid && $isunknown({aw_addr, aw_len})) ||
                (w_valid && $isunknown({w_strb, w_last})) ||
                (ar_valid && $isunknown({ar_addr, ar_len})))
                tb_h264_enc_720p.fail("unknown value on the memory port");
            if (b_valid && b_ready) open_writes--;
            if (r_valid && r_ready && r_last) open_reads--;
            if (r_valid && r_ready && r_resp != 2'b00) injected = 1'b1;
            if (aw_valid && aw_ready) begin
                if (!legal(aw_addr, aw_len) || aw_len != 8'd0)
                    tb_h264_enc_720p.fail($sformatf("write address %h, length %0d", aw_addr, aw_len));
                aq_addr[aq_wr % WQ] = aw_addr;
                aq_wr++;
                open_writes++;
                if (open_writes > most_writes) most_writes = open_writes;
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
                    if (writes == longint'(drop_strobe)) begin
                        strb = strb & (strb - 16'd1);
                        injected = 1'b1;
                    end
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
                beats += longint'(ar_len) + 1;
                open_reads++;
                if (open_reads > most_reads) most_reads = open_reads;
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
            aw_ready <= aq_wr - pq_rd < WQ - 1 && open_writes < write_limit && !stalled(seed, stall, 3, clock);
            w_ready  <= dq_wr - pq_rd < WQ - 1 && !stalled(seed, stall, 4, clock);
            ar_ready <= rq_wr - rq_rd <= RQ - 32 && open_reads < reads &&
                        !stalled(seed, stall, 6, clock);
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
    parameter int H_MBS = 5;                // coded height / 16
    parameter bit AXI4  = 1'b0;             // 1: h264_enc_720p_axi4
    parameter int CROP_BOTTOM = 0;
    localparam logic [27:0] PIC0_BASE = 28'h000_0000;
    localparam logic [27:0] PIC1_BASE = 384 * W_MBS * H_MBS > 28'h020_0000 ? 28'h030_0000 : 28'h020_0000;
    localparam int W = 16 * W_MBS, H = 16 * H_MBS - CROP_BOTTOM;
    localparam int SRC_BYTES = W * H * 3 / 2;
    localparam int PIC_BYTES = W_MBS * H_MBS * 384;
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
    longint line_clocks, frame_lines, max_wait;
    longint timeout, reset_at, reset_len;
    int settle;                             // clocks from a seeded read error to axi_fault, with a margin
    bit verbose, reset_by_rst, ended = 1'b0;
    int fd_txt, fd_yuv, fd_264, fd_rec;
    int pictures = 0, qp_value;
    int pic [0:MAX_PICTURES-1][0:FIELDS-1];

    task automatic fail(input string why);
        if (!ended) begin
            ended = 1'b1;
            $display("TEST FAIL %s: %s (clock %0d)", vec, why, clock);
            $fatal(1, "test failed");
        end
    endtask

    // A whole decimal number. %d would also take the digits before other text, and
    // only the low bits of a number that is too large.
    task automatic read_number(input string name, input string text, output longint number);
        int first;
        number = 0;
        first = 0;
        if (text.len() > 0) if (text[0] == "-" || text[0] == "+") first = 1;
        if (text.len() == first || text.len() > first + 18)
            fail($sformatf("%s is '%s', not a whole number of up to 18 digits", name, text));
        else begin
            for (int i = first; i < text.len(); i++) begin
                if (text[i] < "0" || text[i] > "9")
                    fail($sformatf("%s is '%s', not a whole number of up to 18 digits", name, text));
                number = 10 * number + longint'(text[i]) - 48;
            end
            if (text[0] == "-") number = -number;
        end
    endtask

    // The text of the option +name=<text>. found is $test$plusargs of the name: only that finds an
    // option without text in Vivado's simulator, which takes no name from a variable there.
    task automatic read_text(input string name, input int found, output bit given, output string text);
        text = "";
        given = $value$plusargs({name, "=%s"}, text) != 0;
        if (found != 0 && !given) begin
            // Another option can begin with the same letters: +line and +lines.
            if (!$value$plusargs({name, "%s"}, text)) text = "";
            if (text == "" || text == "=") fail({"+", name, " needs a number"});
        end
    endtask

    // The option +name=<n>, or `otherwise` if it is not given.
    task automatic read_option(input string name, input int found, input longint low, input longint high,
                               input longint otherwise, output longint number);
        string text;
        bit given;
        read_text(name, found, given, text);
        number = otherwise;
        if (given) begin
            read_number({"+", name}, text, number);
            if (number < low || number > high) fail($sformatf("+%s must be %0d to %0d", name, low, high));
        end
    endtask

    // The option +name=<t>, a period in ns: digits with at most one point. %f would take 10,5 as 10.
    task automatic read_period(input string name, input int found, input real otherwise, output real period);
        string text;
        bit given;
        int points;
        read_text(name, found, given, text);
        period = otherwise;
        if (given) begin
            if (!$value$plusargs({name, "=%f"}, period)) period = 0.0;
            points = 0;
            for (int i = 0; i < text.len(); i++)
                if (text[i] == ".") points++;
                else if (text[i] < "0" || text[i] > "9") points = 2;
            if (points > 1 || !(period >= 1.0 && period <= 1000.0)) fail({"+", name, " must be 1 to 1000"});
        end
    endtask

    // The next number of the .txt file.
    task automatic read_word(input string name, output longint number);
        string text;
        number = 0;
        if ($fscanf(fd_txt, "%s", text) != 1) fail("the .txt file is too short");
        else read_number(name, text, number);
    endtask

    // The next number of a picture. The ports take only the low bits, so a larger number would go unnoticed.
    task automatic read_field(input int picture, input int field);
        string name;
        int bits;
        longint value;
        case (field)
            IS_P:       begin name = "is_p";           bits = 1;  end
            FRAME_NUM:  begin name = "frame_num";      bits = 4;  end
            IDR_PIC_ID: begin name = "idr_pic_id";     bits = 4;  end
            GAP:        begin name = "frame_gap";      bits = 8;  end
            CBR:        begin name = "set_cbr";        bits = 1;  end
            MEAN:       begin name = "set_mean";       bits = 24; end
            P_TARGET:   begin name = "set_p_target";   bits = 24; end
            IDR_TARGET: begin name = "set_idr_target"; bits = 24; end
            BUFFER:     begin name = "set_buf";        bits = 24; end
            QP_MIN:     begin name = "set_qp_min";     bits = 6;  end
            QP_MAX:     begin name = "set_qp_max";     bits = 6;  end
            default:    begin name = "the length";     bits = 31; end
        endcase
        name = $sformatf("picture %0d: %s", picture, name);
        read_word(name, value);
        if (value < 0 || value >= (64'sd1 << bits))
            fail($sformatf("%s is %0d, not 0 to %0d", name, value, (64'sd1 << bits) - 1));
        pic[picture][field] = int'(value);
    endtask

    // The optional numbers in the rest of a picture's line. A partial $sscanf can hide text
    // behind them, and Vivado's simulator can write variables for which the line has no value.
    task automatic read_options(input int picture, input string line);
        int field, start;
        longint value;
        byte ch;
        field = SLICE_ROWS;
        start = 0;
        for (int j = 0; j <= line.len(); j++) begin
            if (j == line.len()) ch = " ";
            else ch = line[j];
            if (ch == " " || (ch >= 9 && ch <= 13)) begin
                if (j > start) begin
                    if (field == FIELDS) fail("too many optional fields in the .txt file");
                    read_number("an optional field in the .txt file", line.substr(start, j - 1), value);
                    if (value < -1023 || value > 1023) fail("optional field outside -1023..1023 in the .txt file");
                    if (field < FIELDS) pic[picture][field] = int'(value);
                    field++;
                end
                start = j + 1;
            end
        end
        if (field == REFRESH_ROWS) fail("frame_slice_rows without refresh_rows in the .txt file");
        for (int j = field; j < FIELDS; j++) pic[picture][j] = j == PIC_QP ? qp_value : 0;
    endtask

    initial begin
        real clk_ns, axi_ns, slow, waits;
        string extra;
        int slices, refresh, drop, offset, picture_qp, reads, writes;
        longint number, width, height;
        vec = "";
        verbose = $test$plusargs("verbose") != 0;
        reset_by_rst = !AXI4 || $test$plusargs("reset_by_rst") != 0;
        if (!$value$plusargs("vec=%s", vec)) fail("+vec=<path> is missing");
        read_period("clk_ns", $test$plusargs("clk_ns"), 10.0, clk_ns);
        read_period("axi_ns", $test$plusargs("axi_ns"), 7.7, axi_ns);
        read_option("stall", $test$plusargs("stall"), 0, 90, 25, number);
        stall = int'(number);
        u_mem.stall = stall;
        read_option("seed", $test$plusargs("seed"), -64'sd2147483648, 64'sd2147483647, 1, number);
        seed = int'(number);
        u_mem.seed = seed;
        read_option("lat", $test$plusargs("lat"), 0, 1_000_000, 20, number);
        lat = int'(number);
        u_mem.lat = lat;
        read_option("reads", $test$plusargs("reads"), 1, 64, 64, number);
        reads = int'(number);
        u_mem.reads = reads;
        read_option("writes", $test$plusargs("writes"), 1, 32, 32, number);
        writes = int'(number);
        u_mem.write_limit = writes;
        read_option("reset_at", $test$plusargs("reset_at"), 0, 64'sd1_000_000_000_000, 0, reset_at);
        read_option("reset_len", $test$plusargs("reset_len"), AXI4 ? 1 : 2, 1_000_000_000, 10, reset_len);
        read_option("line", $test$plusargs("line"), 0, 1_000_000_000, 0, line_clocks);
        read_option("lines", $test$plusargs("lines"), longint'(H), 1_000_000, longint'(H), frame_lines);
        read_option("max_wait", $test$plusargs("max_wait"), 0, 64'sd1_000_000_000_000, -1, max_wait);
        if (max_wait >= 0 && line_clocks == 0) fail("+max_wait needs +line");
        read_option("drop_strobe", $test$plusargs("drop_strobe"), 0, 64'sd2147483647, -1, number);
        u_mem.drop_strobe = int'(number);
        read_option("slverr", $test$plusargs("slverr"), 0, 64'sd2147483647, -1, number);
        u_mem.slverr = int'(number);
        if (!AXI4 && number >= 0) fail("+slverr needs the AXI4 variant");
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
        read_word("the width", width);
        read_word("the height", height);
        if (width != longint'(W) || height != longint'(H))
            fail($sformatf("the vector is %0dx%0d, the bench is built for %0dx%0d", width, height, W, H));
        read_word("the number of pictures", number);
        if (number < 1 || number > longint'(MAX_PICTURES)) fail("unsupported number of pictures");
        else pictures = int'(number);
        read_word("the header qp", number);
        if (number < 0 || number > 63) fail("expected header qp in 0..63");
        qp_value = int'(number);
        for (int i = 0; i < pictures; i++) begin
            for (int j = 0; j <= BYTES; j++) read_field(i, j);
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
        if ($fscanf(fd_txt, "%s", extra) == 1) fail("the .txt file has more pictures than its header says");
        slow = AXI4 && axi_ns > clk_ns ? axi_ns / clk_ns : 1.0;     // a slower memory clock stretches everything
        settle = int'(200.0 * slow);
        // The encoder makes less than 80 writes and 40 reads for a macroblock, at most
        // 16 and 8 at a time. If the memory takes fewer, they wait for each other.
        waits = real'(lat + 4) * 100.0 / real'(100 - stall)
                * (80.0 / real'(writes < 16 ? writes : 16) + 40.0 / real'(reads < 8 ? reads : 8));
        read_option("timeout", $test$plusargs("timeout"), 1, 64'sd1_000_000_000_000, 0, timeout);
        if (timeout == 0)
            timeout = line_clocks * frame_lines * longint'(pictures)
                    + longint'(200_000.0 + real'(reset_at)
                               + slow * (real'(reset_len)
                                         + ((8_000.0 + waits) * real'(W_MBS * H_MBS) + 2.0) * real'(pictures)));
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
    wire          picture_done, picture_cycles_valid, boundary_cycles_valid, axi_fault;
    wire  [15:0]  commit_count, max_mb_cycles;
    wire  [23:0]  picture_cycles, boundary_cycles, st_pic_bytes;
    wire  [7:0]   fault_vec;

    wire          mem_clk, mem_rst;
    wire          aw_valid, aw_ready, w_valid, w_ready, w_last, b_valid, b_ready;
    wire          ar_valid, ar_ready, r_valid, r_ready, r_last;
    wire  [27:0]  aw_addr, ar_addr;
    wire  [7:0]   aw_len, ar_len;
    wire  [127:0] w_data, r_data;
    wire  [15:0]  w_strb;
    wire  [1:0]   r_resp;
    wire          write_offered;            // also before the memory is ready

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
        assign write_offered = aw_valid || w_valid;
        // The user guide asks for a reset of the memory side with either reset.
        logic mem_reset = 1'b1;
        always @(posedge axi_clk or posedge rst or posedge axi_rst) mem_reset <= rst || axi_rst;
        assign mem_rst = mem_reset;
        h264_enc_720p_axi4 #(
            .W_MBS(W_MBS), .H_MBS(H_MBS), .CROP_BOTTOM(CROP_BOTTOM),
            .PIC0_BASE(PIC0_BASE), .PIC1_BASE(PIC1_BASE)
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
            .boundary_cycles(boundary_cycles), .boundary_cycles_valid(boundary_cycles_valid),
            .max_mb_cycles(max_mb_cycles),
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
        wire        cmd_ready = cmd_we ? aw_ready : ar_ready;
        wire [27:0] cmd_addr;
        wire [7:0]  cmd_len;
        assign mem_clk  = clk;
        assign mem_rst  = rst;
        assign write_offered = cmd_valid && cmd_we || w_valid;
        assign aw_valid = cmd_valid && cmd_ready && cmd_we;
        assign ar_valid = cmd_valid && cmd_ready && !cmd_we;
        assign aw_addr  = cmd_addr;
        assign ar_addr  = cmd_addr;
        assign aw_len   = cmd_len;
        assign ar_len   = cmd_len;
        assign b_ready  = 1'b1;
        assign axi_fault = 1'b0;
        h264_enc_720p #(
            .W_MBS(W_MBS), .H_MBS(H_MBS), .CROP_BOTTOM(CROP_BOTTOM),
            .PIC0_BASE(PIC0_BASE), .PIC1_BASE(PIC1_BASE)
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
            .boundary_cycles(boundary_cycles), .boundary_cycles_valid(boundary_cycles_valid),
            .max_mb_cycles(max_mb_cycles),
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
    // The beat prepared at this edge can transfer at clock + 1.
    logic [7:0] src [0:SRC_BYTES-1];
    int v_pic, v_pair, v_line, v_beat;
    longint line_due, longest_wait;
    bit first_luma;
    always @(posedge clk) begin
        if (tb_rst) begin
            s_tvalid <= 1'b0;
            line_due = clock + 2;
            longest_wait = 0;
            first_luma = 0;
            v_pic = 0; v_pair = 0; v_line = 0; v_beat = 0;
            if (fd_yuv != 0) void'($rewind(fd_yuv));
        end else if (!s_tvalid || s_tready) begin
            if (s_tvalid && first_luma && clock - line_due > longest_wait) begin
                longest_wait = clock - line_due;
                if (max_wait >= 0 && longest_wait > max_wait)
                    fail($sformatf("too slow for the video, a line has waited %0d clocks", longest_wait));
            end
            s_tvalid <= 1'b0; s_tdata <= 16'hA5A5; s_tuser <= 1'b1; s_tlast <= 1'b1;
            if (v_pic < pictures && (line_clocks == 0 ? !stalled(seed, stall, 1, clock)
                                                       : v_line == 1 || clock + 1 >= line_due)) begin
                int at;
                first_luma = v_line != 1 && v_beat == 0;
                if (v_pair == 0 && v_line == 0 && v_beat == 0 && $fread(src, fd_yuv) != SRC_BYTES)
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
                if (v_beat == W/2) begin
                    if (v_line != 1) line_due += line_clocks;
                    v_beat = 0;
                    v_line++;
                end
                if (v_line == 3)   begin v_line = 0; v_pair++; end
                if (v_pair == H/2) begin
                    line_due += (frame_lines - longint'(H)) * line_clocks;
                    v_pair = 0;
                    v_pic++;
                end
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
                                    picture_cycles_valid, boundary_cycles_valid, max_mb_cycles,
                                    fault_vec, axi_fault}) ||
                        (m_tvalid && $isunknown({m_tdata, m_tlast})) ||
                        (picture_cycles_valid && $isunknown(picture_cycles)) ||
                        (boundary_cycles_valid && $isunknown(boundary_cycles))))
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
                if (!u_mem.untouched())
                    fail($sformatf("picture %0d: a write to the other bank, or one without a response", d_pic));
                d_pic++;
                if (verbose) $display("picture %0d of %0d: %0d clocks", d_pic, pictures, duration);
            end
        end
    end

    // One clock after the encoder has begun a picture it tells the distance from the
    // picture_done before it to this start, at most 2^24 - 1. The start itself cannot
    // be seen from outside.
    longint last_done, distance;
    int     ends, distances;
    always @(posedge clk) begin
        if (tb_rst) begin
            ends = 0; distances = 0;
        end else begin
            if (boundary_cycles_valid) begin
                distances++;
                distance = clock - 1 - last_done;
                if (distance > longint'(24'hFF_FFFF)) distance = longint'(24'hFF_FFFF);
                if (distances != ends) fail("boundary_cycles_valid is not high once after each picture_done");
                else if (boundary_cycles !== 24'(distance))
                    fail($sformatf("boundary_cycles is %0d, not %0d", boundary_cycles, distance));
            end
            if (picture_done) begin ends++; last_done = clock; end
        end
    end

    // --------------------------------------------------------------------- result
    // After the last picture nothing more may come for the time of a macroblock row.
    // At the falling edge all checks of the clock have been made, in any simulator.
    localparam int QUIET = 1000 * W_MBS;
    int tail;
    string waited;
    always @(negedge clk) begin
        if (clock > timeout && timeout > 0)
            fail($sformatf("no end; pictures requested %0d, sent %0d, coded %0d, in memory %0d",
                           c_pic, v_pic, o_pic, d_pic));
        if (tb_rst) tail = 0;
        else begin
            if (fault_vec !== 8'd0) fail($sformatf("fault_vec is %b", fault_vec));
            if (axi_fault !== 1'b0) fail("axi_fault is set");
            if (o_pic == pictures && d_pic == pictures) tail++;     // 1 in the clock that completed the last picture
            if (tail > 0 && write_offered) fail("the memory has been written after the last picture");
            if (tail > QUIET + (u_mem.injected ? settle : 0) && !ended) begin
                if ($fgetc(fd_264) >= 0) fail("the stream is shorter than the .264 file");
                if ($fgetc(fd_yuv) >= 0) fail("the .yuv file has more pictures than the .txt file");
                if ($fgetc(fd_rec) >= 0) fail("the .rec.yuv file has more pictures than the .txt file");
                if (!u_mem.untouched()) fail("the memory has been written after the last picture");
                if (took_requests != pictures) fail("a request has not been taken");
                if (took_beats != pictures * (SRC_BYTES / 2)) fail("a part of the video has not been taken");
                if (restarts != (reset_at > 0 ? 1 : 0)) fail("the pictures ended before the reset");
                if (commit_count !== 16'(pictures)) fail("commit_count is wrong");
                if (distances != pictures - 1) fail("boundary_cycles_valid is missing");
                // Two macroblocks of a picture are never further apart than its start and end.
                if (max_mb_cycles == 16'd0 || longint'(max_mb_cycles) > slowest) fail("max_mb_cycles is wrong");
                if (pic[pictures-1][CBR] != 0 && st_pic_bytes !== 24'(pic[pictures-1][BYTES]))
                    fail("st_pic_bytes is wrong");
                if (verbose) begin
                    $display("memory: %0d writes, %0d reads of %0d beats", u_mem.writes, u_mem.bursts, u_mem.beats);
                    $display("memory: at most %0d writes and %0d reads in progress",
                             u_mem.most_writes, u_mem.most_reads);
                end
                if ((u_mem.drop_strobe >= 0 || u_mem.slverr >= 0) && !u_mem.injected)
                    fail("the seeded fault has not happened");
                waited = "";
                if (line_clocks > 0) waited = $sformatf(", longest wait of a line %0d clocks", longest_wait);
                if (!ended) $display(
                    "TEST PASS %s: %0d pictures, %0d bytes, slowest picture %0d clocks%s (AXI4 %0d, lat %0d, \
stall %0d, seed %0d)",
                    vec, pictures, o_total, slowest, waited, AXI4, lat, stall, seed);
                ended = 1'b1;
                $finish;
            end
        end
    end
endmodule
`default_nettype wire
