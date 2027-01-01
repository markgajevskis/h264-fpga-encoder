// Copyright 2026 Mark Gajevskis
// SPDX-License-Identifier: Apache-2.0

// Hold the part of the reference picture that the motion search reads: ten macroblock columns.
// The window loads them in pairs, in raster order. A pair has the lines of one macroblock row and the
// margin above and below it, 7 lines for luma and 3 for each chroma plane. There is room for five pairs.
// A pair makes room for the next one as soon as no search needs it.
//
// commit_pulse names a complete picture by its byte address, a multiple of 16. The window starts again
// with this picture. A command on the port stays there until it is taken, also over a commit, and replies
// for the picture before are dropped. The memory returns reads in the order of the commands.
//
// While ref_ready is high, the search can read the beats around the next macroblock in raster order. Give
// the plane, the line in the plane and the beat in the line, both clipped to the picture. Data follows one
// clock later. The search range is five luma beats wide, with the beat of the macroblock in the middle, and
// three beats for each chroma plane, on the lines of the macroblock and of the margins above and below.
// The data of any other read is not specified, and there is no fault. Mark the last read of a macroblock
// with ref_rd_last. In the clock of commit_pulse no read is allowed, even if ref_ready is still high.
`default_nettype none
(* use_dsp = "no" *)
module ref_window_cache #(
    parameter int W_MBS = 80,
    parameter int H_MBS = 45,
    parameter int READS = 8,           // commands in flight
    localparam int X_W = $clog2(W_MBS),
    localparam int Y_W = $clog2(H_MBS)
) (
    input  wire              clk, rst,
    input  wire              commit_pulse,
    input  wire [27:0]       ref_base,
    output logic             ref_ready,
    input  wire              ref_rd_valid,
    input  wire [1:0]        ref_rd_plane,
    input  wire [Y_W+3:0]    ref_rd_row,
    input  wire [X_W-1:0]    ref_rd_col,
    input  wire              ref_rd_last,
    output logic             ref_rd_data_valid,
    output logic [127:0]     ref_rd_beat,
    output logic             fault,

    output wire              m_cmd_valid,
    input  wire              m_cmd_ready,
    output wire              m_cmd_we,
    output wire [27:0]       m_cmd_addr,
    output wire [7:0]        m_cmd_len,
    output wire              m_wdata_valid,
    output wire [127:0]      m_wdata,
    output wire [15:0]       m_wstrb,
    output wire              m_wlast,
    input  wire              m_rdata_valid,
    output wire              m_rdata_ready,
    input  wire [127:0]      m_rdata,
    input  wire              m_rlast
);
    localparam int PAIRS = 5;
    localparam int Q_W = (READS > 1) ? $clog2(READS) : 1;
    localparam int POS_W = $clog2(W_MBS * H_MBS * 16);
    localparam logic [X_W-2:0] LAST_K = (X_W-1)'(W_MBS/2 - 1);
    localparam logic [3:0] LAST_BANK = 4'(3 * (PAIRS - 1));

    // ---- Circular store ----
    // Each place starts at a multiple of three 32-beat banks. Lines retain their
    // low bits. The two luma banks cover 32 lines and the chroma bank covers 16.
    function automatic logic [3:0] successor(input logic [3:0] bank);
        return (bank == LAST_BANK) ? 4'd0 : bank + 4'd3;
    endfunction

    function automatic logic [8:0] location(input logic [3:0] bank, input logic [1:0] plane,
                                            input logic [4:0] line, input logic side);
        logic [6:0] offset;
        offset = plane == 0 ? {1'b0, line, side} : {2'b10, plane[0], line[3:0]};
        return {bank + 4'(offset[6:5]), offset[4:0]};
    endfunction

    // The macroblock that is searched next and its pair, both counted from the start of the row.
    logic [X_W-1:0] x;
    wire [X_W-2:0] k = x[X_W-1:1];
    wire read = ref_rd_valid && ref_ready && !commit_pulse;
    wire advance = read && ref_rd_last && x[0];
    wire [X_W-2:0] next_k = !advance ? k : (k == LAST_K) ? '0 : k + 1'b1;
    logic [3:0] left_bank, center_bank, right_bank;

    // The clipped pair differs from k by at most one, even at a picture edge.
    wire [1:0] column = (ref_rd_plane == 0) ? 2'(ref_rd_col >> 1) : ref_rd_col[1:0];
    wire [1:0] delta = column - 2'(k);
    wire [3:0] rd_bank = !delta[0] ? center_bank : delta[1] ? left_bank : right_bank;
    wire [8:0] rd_addr = location(rd_bank, ref_rd_plane, ref_rd_row[4:0], ref_rd_col[0]);

    // ---- Return queue ----
    // Reserve the entry when offering a command. This includes a stalled command
    // in the prefix to discard, even if several commits precede its acceptance.
    typedef struct packed {
        logic [8:0] addr;
        logic two;
        logic end_pair;
    } tag_t;
    tag_t tags [READS];
    logic [Q_W-1:0] head, tail;
    logic [Q_W:0] pending, discard;
    logic second;
    wire tag_t front = tags[head];
    wire last = !front.two || second;
    wire pop = m_rdata_valid && pending != 0 && last;
    wire write = m_rdata_valid && pending != 0 && discard == 0 && !commit_pulse && !rst;
    // The last command of a pair is a line of Cr and has one beat.
    wire finish = write && front.end_pair;
    wire [8:0] wr_addr = {front.addr[8:1], front.addr[0] || second};

    (* ram_style = "block" *) logic [127:0] window [512];
    always_ff @(posedge clk) begin
        if (write) window[wr_addr] <= m_rdata;
        if (read) ref_rd_beat <= window[rd_addr];
    end

    // ---- Refill addresses ----
    // Work in beats. At each plane start add its fixed offset and top margin
    // to the base. Then add the row and pair position. Walk by the plane stride.
    typedef enum logic [2:0] {IDLE, PAIR, PLANE, FIRST, LINE} state_t;
    state_t state;
    logic [23:0] base, address, cmd_addr;
    logic [POS_W-1:0] position;
    logic [Y_W-1:0] row;
    logic [X_W-2:0] pair_x;
    logic [3:0] bank;
    logic [1:0] plane;
    logic [4:0] line;
    logic side, valid, two;
    logic [2:0] started, loaded;

    wire chroma = plane != 0;
    wire bottom = row == Y_W'(H_MBS - 1);
    wire [4:0] first_line = row == 0 ? 5'd0 : chroma ? {1'b0, !row[0], 3'd5} : {!row[0], 4'd9};
    wire end_line = chroma ? line[3:0] == (bottom ? {row[0], 3'd7} : {!row[0], 3'd2})
                           : line == (bottom ? {row[0], 4'd15} : {!row[0], 4'd6});
    wire split = !chroma && !side && address[7:0] == 8'hff;
    wire end_pair = plane == 2 && end_line;
    wire space = started < (k == 0 ? 3'(PAIRS) : 3'(PAIRS - 1));
    wire begin_pair = state == PAIR && space;
    wire offer = state == LINE && !valid && pending < (Q_W+1)'(READS) && !commit_pulse;
    wire [8:0] target = location(bank, plane, line, side);

    localparam int CB = W_MBS * H_MBS * 16;
    localparam int CR = W_MBS * H_MBS * 20;
    wire [23:0] bias = !chroma ? 24'(row == 0 ? 0 : -7 * W_MBS) :
                        24'((plane == 1 ? CB : CR) - (row == 0 ? 0 : 3 * W_MBS/2));
    wire [POS_W-1:0] origin = POS_W'(row) * POS_W'(W_MBS);
    wire [23:0] stride = split ? 24'd1 : chroma ? 24'(W_MBS/2) : 24'(W_MBS) - 24'(side);
    wire [23:0] step = state == FIRST ? 24'(position) : stride;

    always_ff @(posedge clk) begin
        if (rst || commit_pulse) begin
            state <= rst ? IDLE : PAIR;
            base <= ref_base[27:4];
            pair_x <= '0;
            row <= '0;
            bank <= '0;
        end else begin
            unique case (state)
                PAIR: if (space) begin
                    plane <= '0;
                    state <= PLANE;
                end
                PLANE: begin
                    address <= base + bias;
                    position <= (chroma ? origin << 2 : origin << 4)
                                + (chroma ? POS_W'(pair_x) : POS_W'(pair_x) << 1);
                    line <= first_line;
                    side <= 1'b0;
                    state <= FIRST;
                end
                FIRST, LINE: if (state == FIRST || offer) begin
                    address <= address + step;
                    if (state == FIRST) begin
                        state <= LINE;
                    end else if (split) begin
                        side <= 1'b1;
                    end else if (!end_line) begin
                        side <= 1'b0;
                        line <= line + 1'b1;
                    end else if (!end_pair) begin
                        plane <= plane + 1'b1;
                        state <= PLANE;
                    end else begin
                        bank <= successor(bank);
                        pair_x <= pair_x == LAST_K ? '0 : pair_x + 1'b1;
                        if (pair_x == LAST_K) row <= row + 1'b1;
                        state <= (bottom && pair_x == LAST_K) ? IDLE : PAIR;
                    end
                end
                default: state <= IDLE;
            endcase
        end
    end

    // ---- Burst port ----
    assign m_cmd_valid = valid;
    assign m_cmd_we = 1'b0;
    assign m_cmd_addr = {cmd_addr, 4'b0};
    assign m_cmd_len = {7'b0, two};
    assign m_wdata_valid = 1'b0;
    assign m_wdata = '0;
    assign m_wstrb = '0;
    assign m_wlast = 1'b0;
    assign m_rdata_ready = 1'b1;

    always_ff @(posedge clk) begin
        if (rst) begin
            valid <= 1'b0;
            head <= '0;
            tail <= '0;
            pending <= '0;
            discard <= '0;
            second <= 1'b0;
        end else begin
            if (offer) begin
                valid <= 1'b1;
                cmd_addr <= address;
                two <= !chroma && !side && !split;
                tags[tail] <= {target, !chroma && !side && !split, end_pair};
                tail <= tail == Q_W'(READS-1) ? '0 : tail + 1'b1;
            end else if (m_cmd_ready) begin
                valid <= 1'b0;
            end
            if (m_rdata_valid) second <= !last;
            if (pop) head <= head == Q_W'(READS-1) ? '0 : head + 1'b1;
            case ({offer, pop})
                2'b10: pending <= pending + 1'b1;
                2'b01: pending <= pending - 1'b1;
                default: ;
            endcase
            if (commit_pulse) discard <= pending - (Q_W+1)'(pop);
            else if (pop && discard != 0) discard <= discard - 1'b1;
        end
    end

    // ---- Search progress ----
    // Count the pairs from k on in raster order, also those of the next rows. The left
    // neighbour of k is not counted. At the start of a row there is none, so one more pair
    // fits. At the end there is no right neighbour, so one complete pair is enough.
    wire [2:0] next_loaded = loaded + 3'(finish) - 3'(advance);
    always_ff @(posedge clk) begin
        if (rst || commit_pulse) begin
            x <= '0;
            left_bank <= LAST_BANK;
            center_bank <= 4'd0;
            right_bank <= 4'd3;
            started <= '0;
            loaded <= '0;
            ref_ready <= 1'b0;
        end else begin
            if (read && ref_rd_last) x <= {next_k, !x[0]};
            if (advance) begin
                left_bank <= center_bank;
                center_bank <= right_bank;
                right_bank <= successor(right_bank);
            end
            started <= started + 3'(begin_pair) - 3'(advance);
            loaded <= next_loaded;
            ref_ready <= next_loaded >= (next_k == LAST_K ? 3'd1 : 3'd2);
        end
    end

    always_ff @(posedge clk) begin
        if (rst) begin
            ref_rd_data_valid <= 1'b0;
            fault <= 1'b0;
        end else begin
            ref_rd_data_valid <= read;
            if ((ref_rd_valid && !read) || (ref_rd_last && !ref_rd_valid) ||
                (m_rdata_valid && (pending == 0 || m_rlast != last)))
                fault <= 1'b1;
        end
    end

`ifndef SYNTHESIS
    initial begin
        if (W_MBS < 4 || W_MBS % 2 != 0 || H_MBS < 3)
            $fatal(1, "ref_window_cache: need even width >= 4 and height >= 3");
        if (READS < 1) $fatal(1, "ref_window_cache: need at least one read");
    end
    // A place is complete before a search reads it. So the two ports of the memory never use the same address
    // in one clock, and it does not matter how the block RAM treats that. A place has 96 beats.
    always @(posedge clk)
        if (read && write && rd_addr / 96 == wr_addr / 96)
            $fatal(1, "ref_window_cache: address %0d is read while its place is loaded", rd_addr);
`endif
endmodule
`default_nettype wire
