// Copyright 2026 Mark Gajevskis
// SPDX-License-Identifier: Apache-2.0

// Assemble the 13 neighbouring luma samples for one I4x4 prediction.
// Load four samples per clock, first sample in bits 7:0. Bank 0 holds 64 source words
// in raster order. Banks 2 and 4 accept four words each from the top and left edges.
// Bank 3 needs only word zero from above right. The tail writes reconstructed internal
// edges through scratch_we while the front can load the next macroblock.
//
// Finish the required writes before start. Supply blk in the block order of the standard,
// the external availability flags, corner and edge selections with start. Preview uses
// source samples inside the macroblock. Other requests use reconstructed samples.
// One clock later ring_q runs up the left edge, through the corner and across the top
// from left to right. Results hold until the next request. row_rdata reads the source
// memory combinationally.

module ring_builder  (
    input  logic          clk,
    input  logic          rst,
    // Source and external edge writes from the front.
    input  logic          load_we,
    input  logic [3:0]    load_bank,
    input  logic [5:0]    load_addr,
    input  logic [31:0]   load_data,
    // Independent reconstructed luma writes from the tail, in the same raster layout.
    input  logic          scratch_we,
    input  logic [5:0]    scratch_addr,
    input  logic [31:0]   scratch_data,
    // During prediction in the tail these edges replace the front's external words.
    input  logic          cross_from_tail,
    input  logic [127:0]  tail_top,
    input  logic [31:0]   tail_top_right,
    input  logic [127:0]  tail_left,
    // Block request and availability of neighbours outside the macroblock.
    input  logic          start,
    input  logic [3:0]    blk,
    input  logic          preview_mode,
    input  logic          top_av,
    input  logic          top_right_av,
    input  logic          left_av,
    input  logic          corner_av,
    input  logic [7:0]    corner_px,
    // Registered ring. avail_q[0..3] refers to top, above right, left and corner.
    output logic [7:0]    ring_q [13],
    output logic          avail_q [4],
    // Direct read of a source word, independent of start.
    input  logic [5:0]    row_raddr,
    output logic [31:0]   row_rdata
);

    (* ram_style = "distributed" *) logic [31:0] src_mem [0:63];

    // ---- Edge memories ----
    // Independent reads supply the top and above-right words, the left column and
    // the corner in one clock. Store columns in byte lanes so a row write can update
    // one sample. The corner read uses only the last byte of a column word.
    (* ram_style = "distributed" *) logic [31:0] src_top_r0 [0:15];
    (* ram_style = "distributed" *) logic [31:0] src_top_r1 [0:15];
    (* ram_style = "distributed" *) logic [31:0] scratch_top_r0 [0:15];
    (* ram_style = "distributed" *) logic [31:0] scratch_top_r1 [0:15];
    (* ram_style = "distributed" *) logic [7:0] src_left_r0_b0 [0:15];
    (* ram_style = "distributed" *) logic [7:0] src_left_r0_b1 [0:15];
    (* ram_style = "distributed" *) logic [7:0] src_left_r0_b2 [0:15];
    (* ram_style = "distributed" *) logic [7:0] src_left_r0_b3 [0:15];
    (* ram_style = "distributed" *) logic [7:0] src_left_r1_b3 [0:15];
    (* ram_style = "distributed" *) logic [7:0] scratch_left_r0_b0 [0:15];
    (* ram_style = "distributed" *) logic [7:0] scratch_left_r0_b1 [0:15];
    (* ram_style = "distributed" *) logic [7:0] scratch_left_r0_b2 [0:15];
    (* ram_style = "distributed" *) logic [7:0] scratch_left_r0_b3 [0:15];
    (* ram_style = "distributed" *) logic [7:0] scratch_left_r1_b3 [0:15];

    logic [3:0] combo;
    logic [3:0] avail_d;
    logic [7:0] ring_d [13];
    logic [1:0] bi;
    logic [1:0] bj;
    logic tr_forbidden;

    logic [31:0] src_read_word;

    assign src_read_word = src_mem[row_raddr];
    assign row_rdata = src_read_word;

    function automatic logic [7:0] beat_byte(
        input logic [31:0] word,
        input logic [1:0] byte_sel
    );
        unique case (byte_sel)
            2'd0: beat_byte = word[7:0];
            2'd1: beat_byte = word[15:8];
            2'd2: beat_byte = word[23:16];
            default: beat_byte = word[31:24];
        endcase
    endfunction

    function automatic logic [31:0] top_edge_word0(
        input logic use_source,
        input logic [1:0] edge_sel,
        input logic [1:0] word_sel
    );
        if (use_source)
            top_edge_word0 = src_top_r0[{edge_sel, word_sel}];
        else
            top_edge_word0 = scratch_top_r0[{edge_sel, word_sel}];
    endfunction

    function automatic logic [31:0] top_edge_word1(
        input logic use_source,
        input logic [1:0] edge_sel,
        input logic [1:0] word_sel
    );
        if (use_source)
            top_edge_word1 = src_top_r1[{edge_sel, word_sel}];
        else
            top_edge_word1 = scratch_top_r1[{edge_sel, word_sel}];
    endfunction

    function automatic logic [31:0] left_edge_word0(
        input logic use_source,
        input logic [1:0] edge_sel,
        input logic [1:0] word_sel
    );
        logic [3:0] read_addr;
        begin
            read_addr = {edge_sel, word_sel};
            if (use_source)
                left_edge_word0 = {
                    src_left_r0_b3[read_addr],
                    src_left_r0_b2[read_addr],
                    src_left_r0_b1[read_addr],
                    src_left_r0_b0[read_addr]
                };
            else
                left_edge_word0 = {
                    scratch_left_r0_b3[read_addr],
                    scratch_left_r0_b2[read_addr],
                    scratch_left_r0_b1[read_addr],
                    scratch_left_r0_b0[read_addr]
                };
        end
    endfunction

    function automatic logic [7:0] left_edge_corner(
        input logic use_source,
        input logic [1:0] edge_sel,
        input logic [1:0] word_sel
    );
        logic [3:0] read_addr;
        read_addr = {edge_sel, word_sel};
        left_edge_corner = use_source ? src_left_r1_b3[read_addr] : scratch_left_r1_b3[read_addr];
    endfunction

    // ---- Neighbour availability ----
    // In the block order of the standard the block above right follows blocks 3 and 11.
    // For blocks 7, 13 and 15 it lies in the macroblock to the right. None can supply samples.
    function automatic logic [3:0] neighbours(input logic [3:0] b, input logic [3:0] mb);
        logic top_row, left_col;
        top_row = !b[3] && !b[1];
        left_col = !b[2] && !b[0];
        neighbours[0] = top_row ? mb[0] : 1'b1;
        neighbours[1] = !top_row ? !(b == 4'd3 || b == 4'd7 || b == 4'd11 || b == 4'd13 || b == 4'd15)
                      : b == 4'd5 ? mb[1] : mb[0];
        neighbours[2] = left_col ? mb[2] : 1'b1;
        neighbours[3] = top_row ? (left_col ? mb[3] : mb[0]) : left_col ? mb[2] : 1'b1;
    endfunction

    integer pos;
    logic [31:0] left_word_d;
    logic [7:0] corner_d;
    logic [31:0] top_word_d;
    logic [31:0] top_right_word_d;
    logic [3:0] avail_all_in;

    // ---- Ring assembly ----
    // Split the block index into row bi and column bj. Leave missing neighbours at zero
    // except for the above-right extension.
    always_comb begin
        bi = {blk[3], blk[1]};
        bj = {blk[2], blk[0]};
        combo = {corner_av, left_av, top_right_av, top_av};

        avail_d = neighbours(blk, combo);

        // Assuming all external neighbours exist isolates the block order restrictions.
        avail_all_in = neighbours(blk, 4'd15);
        tr_forbidden = !avail_all_in[1];

        for (pos = 0; pos < 13; pos = pos + 1)
            ring_d[pos] = 8'd0;
        // At macroblock boundaries select the front's external words even when
        // using reconstructed internal samples. The tail can override these words below.
        left_word_d = left_edge_word0(preview_mode || bj == 0, bj - 1'b1, bi);
        corner_d = left_edge_corner(preview_mode || bi == 0 || bj == 0,
                                    bj - 1'b1, bi - 1'b1);
        top_word_d = top_edge_word0(preview_mode || bi == 0, bi - 1'b1, bj);
        top_right_word_d = top_edge_word1(preview_mode || bi == 0,
                                          bi - 1'b1, bj + 1'b1);

        if (bj == 0 && cross_from_tail)
            left_word_d = tail_left[{bi, 5'b0} +: 32];
        for (pos = 0; pos < 4; pos = pos + 1) begin
            if ((bj != 0) || left_av)
                ring_d[pos] = beat_byte(
                    left_word_d, 2'(3 - pos)
                );
        end

        // The corner is internal, on a shared edge, or the macroblock corner itself.
        if (bi != 0 && bj != 0)
            ring_d[4] = corner_d;
        else if (bi == 0 && bj != 0 && top_av)
            ring_d[4] = cross_from_tail ? tail_top[{(bj - 1'b1), 5'b11000} +: 8]
                                        : corner_d;
        else if (bi != 0 && bj == 0 && left_av)
            ring_d[4] = cross_from_tail ? tail_left[{(bi - 1'b1), 5'b11000} +: 8]
                                        : corner_d;
        else if (bi == 0 && bj == 0 && corner_av)
            ring_d[4] = corner_px;

        if (bi == 0 && cross_from_tail)
            top_word_d = tail_top[{bj, 5'b0} +: 32];
        if ((bi != 0) || top_av)
            for (pos = 5; pos < 9; pos = pos + 1)
                ring_d[pos] = beat_byte(top_word_d, 2'(pos - 5));

        // Only the top-right block can reach into the macroblock above right.
        if (!tr_forbidden) begin
            if (bi == 0 && cross_from_tail)
                top_right_word_d = (bj == 3) ? tail_top_right
                                             : tail_top[{(bj + 1'b1), 5'b0} +: 32];
            if ((bi != 0) || ((bj != 3) && top_av) ||
                ((bi == 0) && (bj == 3) && top_right_av))
                for (pos = 9; pos < 13; pos = pos + 1)
                    ring_d[pos] =
                        beat_byte(top_right_word_d, 2'(pos - 9));
        end

        // Extend the last top sample across missing above-right positions.
        if (avail_d[0] && !avail_d[1])
            for (pos = 9; pos < 13; pos = pos + 1)
                ring_d[pos] = ring_d[8];
    end

    // ---- Source and external edge writes ----
    // Only three internal boundaries per axis can feed another block. Use index 3
    // for the external edge so subtracting one from row or column zero selects it.
    wire src_we = load_we && load_bank == 4'd0;
    wire top_we = load_we && load_bank == 4'd2 && load_addr < 4;
    wire tr_we = load_we && load_bank == 4'd3 && load_addr == 0;
    wire left_we = load_we && load_bank == 4'd4 && load_addr < 4;
    wire inner_top = src_we && load_addr[3:2] == 2'd3 && load_addr[5:4] != 2'd3;
    wire inner_left = src_we && load_addr[1:0] != 2'd3;
    wire [3:0] top_addr = {src_we ? load_addr[5:4] : 2'd3, load_addr[1:0]};
    wire [3:0] left_addr = left_we ? {2'd3, load_addr[1:0]}
                                    : {load_addr[1:0], load_addr[5:4]};
    wire [3:0] corner_addr = top_we ? {load_addr[1:0], 2'd3} : left_addr;

    // Only scratch_we can update the reconstructed edges.
    wire        scratch_row_hit = (scratch_addr[5:2] == 4'd3) ||
                                  (scratch_addr[5:2] == 4'd7) ||
                                  (scratch_addr[5:2] == 4'd11);
    wire [1:0]  scratch_row_sel = (scratch_addr[5:2] == 4'd3) ? 2'd0 :
                                  (scratch_addr[5:2] == 4'd7) ? 2'd1 : 2'd2;

    always_ff @(posedge clk) begin
        if (src_we)
            src_mem[load_addr] <= load_data;
        if (inner_top || top_we)
            src_top_r0[top_addr] <= load_data;
        // The second read is one word to the right. At the right boundary its
        // column wraps to zero, where the first word from above right belongs.
        if (inner_top || (top_we && load_addr != 0) || tr_we)
            src_top_r1[top_addr] <= load_data;

        // An internal write supplies one column byte. A bank-4 write
        // supplies all four lanes of a left word together.
        if ((inner_left && load_addr[3:2] == 2'd0) || left_we)
            src_left_r0_b0[left_addr] <= left_we ? load_data[7:0] : load_data[31:24];
        if ((inner_left && load_addr[3:2] == 2'd1) || left_we)
            src_left_r0_b1[left_addr] <= left_we ? load_data[15:8] : load_data[31:24];
        if ((inner_left && load_addr[3:2] == 2'd2) || left_we)
            src_left_r0_b2[left_addr] <= left_we ? load_data[23:16] : load_data[31:24];
        if ((inner_left && load_addr[3:2] == 2'd3) || left_we)
            src_left_r0_b3[left_addr] <= load_data[31:24];

        // A corner needs only byte 3. No internal corner uses row 15, leaving
        // {column,3} available for the last sample of each external top word.
        if ((inner_left && inner_top) || top_we || left_we)
            src_left_r1_b3[corner_addr] <= load_data[31:24];

        // ---- Reconstructed edges ----
        // Save rows 3, 7 and 11 for top reads and columns 3, 7 and 11 for left reads.
        if (scratch_we) begin
            if (scratch_row_hit) begin
                scratch_top_r0[{scratch_row_sel, scratch_addr[1:0]}] <= scratch_data;
                scratch_top_r1[{scratch_row_sel, scratch_addr[1:0]}] <= scratch_data;
            end
            if (scratch_addr[1:0] != 2'd3) begin
                unique case (scratch_addr[3:2])
                    2'd0: scratch_left_r0_b0[{scratch_addr[1:0], scratch_addr[5:4]}] <= scratch_data[31:24];
                    2'd1: scratch_left_r0_b1[{scratch_addr[1:0], scratch_addr[5:4]}] <= scratch_data[31:24];
                    2'd2: scratch_left_r0_b2[{scratch_addr[1:0], scratch_addr[5:4]}] <= scratch_data[31:24];
                    default: begin
                        scratch_left_r0_b3[{scratch_addr[1:0], scratch_addr[5:4]}] <= scratch_data[31:24];
                        scratch_left_r1_b3[{scratch_addr[1:0], scratch_addr[5:4]}] <= scratch_data[31:24];
                    end
                endcase
            end
        end
    end

    // Reset inhibits ring capture. Memory writes remain independent of reset.
    integer reg_pos;
    always_ff @(posedge clk) begin
        if (!rst) begin
            if (start) begin
                for (reg_pos = 0; reg_pos < 13; reg_pos = reg_pos + 1)
                    ring_q[reg_pos] <= ring_d[reg_pos];
                for (reg_pos = 0; reg_pos < 4; reg_pos = reg_pos + 1)
                    avail_q[reg_pos] <= avail_d[reg_pos];
            end
        end
    end
endmodule
