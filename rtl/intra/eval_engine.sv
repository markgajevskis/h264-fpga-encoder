// Copyright 2026 Mark Gajevskis
// SPDX-License-Identifier: Apache-2.0

// Evaluate intra prediction modes for the front of mb_engine, which decides on a macroblock, and
// rebuild chosen I4x4 rows for its tail, which reconstructs the macroblock decided before.
// The front works with reconstructed samples above the macroblock and with source samples to the
// left and inside it. The tail works with reconstructed samples everywhere.
// The ring builder supplies luma neighbours and source words. Three groups of four
// lanes compare modes by SAD and share the prediction arithmetic with the tail.
//
// Write four samples per word, first in bits 7:0, and source words in raster order. Load
// the I16 top and left edges in banks 5 and 6, Cb edges in 7 and 8, Cr edges in 9 and 10,
// and source Cb and Cr in 11 and 12. Raise mb_eval_start after these loads. Before the
// first preview load source Y in bank 0 and top, above-right and left edges in 2, 3 and 4.
// Keep these data through mb_eval_done. Use scratch_we for reconstructed luma.
//
// Request each of the 16 blocks with start and preview_mode high. For a rebuild
// use regen_start with preview_mode low and the tail's block and neighbours.
// Hold each request until accepted, then lower it before reuse. Rebuilds have priority
// when both can start. Present the shared inputs for the request being accepted.
//
// Without rebuilds, previews can start 16 clocks apart. done identifies the winning
// mode and block 21 clocks after acceptance. The last preview starts chroma evaluation
// automatically. mb_eval_done follows 57 clocks after that acceptance. A rebuild
// returns four consecutive rows starting four clocks after regen_accepted.

module eval_engine (
    input  logic          clk,
    input  logic          rst,
    // Front writes one group of four samples per clock.
    input  logic          load_we,
    input  logic [3:0]    load_bank,
    input  logic [5:0]    load_addr,
    input  logic [31:0]   load_data,
    // Reconstructed luma writes and the tail's external neighbours for rebuilding.
    input  logic          scratch_we,
    input  logic [5:0]    scratch_addr,
    input  logic [31:0]   scratch_data,
    input  logic [127:0]  tail_top,
    input  logic [31:0]   tail_top_right,
    input  logic [127:0]  tail_left,
    // Use the same tag for the macroblock start and all its previews.
    input  logic          mb_tag,
    // Request acknowledgements and shared block and neighbour inputs.
    output logic          start_accepted,
    output logic          regen_accepted,
    input  logic          start,
    input  logic [3:0]    blk,
    input  logic          preview_mode,
    input  logic          top_av,
    input  logic          top_right_av,
    input  logic          left_av,
    input  logic          corner_av,
    input  logic [7:0]    corner_px,
    // Begin a macroblock with the available edges for I16 and chroma.
    input  logic          mb_eval_start,
    input  logic          i16_top_av,
    input  logic          i16_left_av,
    // Per-block preview result.
    output logic          done,
    output logic [3:0]    done_blk,
    output logic [3:0]    best_mode_q,
    // I16 mode and SAD, joint chroma mode and sum of winning I4x4 SADs.
    output logic          mb_eval_done,
    output logic [1:0]    i16_best_q,
    output logic [16:0]   i16_best_sad,
    output logic [1:0]    chroma_best_q,
    output logic [16:0]   inxn_preview_sum_q,
    // Tail request for the chosen mode. Consume all four rows as they arrive.
    input  logic          regen_start,
    input  logic [3:0]    regen_mode,
    output logic          regen_valid,
    // Address synchronous source memory one clock before the corresponding rebuilt row.
    output logic [1:0]    regen_row_next,
    output logic [7:0]    regen_px [4]
);

    // ---- Shared ring and source memory ----
    // Either acceptance captures one ring. A rebuild selects the tail's external
    // neighbours so the front can retain its own for the next preview.
    logic [7:0] ring_from_builder [13];
    logic       avail_from_builder [4];
    logic       rebuild_accept;
    logic       accept;
    logic [5:0]  row_raddr;
    logic [31:0] row_rdata;

    ring_builder u_ring_builder (
        .clk              (clk),
        .rst              (rst),
        .load_we          (load_we),
        .load_bank        (load_bank),
        .load_addr        (load_addr),
        .load_data        (load_data),
        .scratch_we       (scratch_we),
        .scratch_addr     (scratch_addr),
        .scratch_data     (scratch_data),
        .cross_from_tail  (rebuild_accept),
        .tail_top         (tail_top),
        .tail_top_right   (tail_top_right),
        .tail_left        (tail_left),
        .start            (accept || rebuild_accept),
        .blk              (blk),
        .preview_mode     (preview_mode),
        .top_av           (top_av),
        .top_right_av     (top_right_av),
        .left_av          (left_av),
        .corner_av        (corner_av),
        .corner_px        (corner_px),
        .ring_q           (ring_from_builder),
        .avail_q          (avail_from_builder),
        .row_raddr        (row_raddr),
        .row_rdata        (row_rdata)
    );

    assign start_accepted = accept;

    logic regen_accept;
    assign regen_accepted = regen_accept;

    // ---- I16 and chroma loads ----
    // Pack four words per luma edge and two per chroma edge into the edge memory.
    // The high chroma source address bit distinguishes Cr from Cb.
    wire edge_we = load_we &&
        (((load_bank == 4'd5 || load_bank == 4'd6) && load_addr < 4) ||
         ((load_bank >= 4'd7 && load_bank <= 4'd10) && load_addr < 2));
    // Each plane occupies contiguous addresses, top words first and left words second.
    wire [3:0] edge_waddr = (load_bank <= 4'd6) ?
        {1'b0, !load_bank[0], load_addr[1:0]} :
        {1'b1, load_bank >= 4'd9, !load_bank[0], load_addr[0]};

    eval_lanes u_lanes (
        .clk, .rst,
        .edge_we, .edge_waddr,
        .chroma_we(load_we && (load_bank == 4'd11 || load_bank == 4'd12) && load_addr < 16),
        .chroma_waddr({load_bank == 4'd12, load_addr[3:0]}), .load_data,
        .ring_rebuild(rebuild_accept),
        .ring_q(ring_from_builder), .avail_q(avail_from_builder),
        .src_raddr(row_raddr), .src_rdata(row_rdata),
        .start, .blk, .preview_mode, .mb_tag, .start_accepted(accept),
        .done, .done_blk, .best_mode_q,
        .mb_eval_start, .i16_top_av, .i16_left_av, .mb_eval_done,
        .i16_best_q, .i16_best_sad_q(i16_best_sad),
        .chroma_best_q, .inxn_preview_sum_q,
        .regen_start, .regen_mode, .regen_accepted(regen_accept),
        .regen_valid, .regen_row_next, .regen_px
    );
endmodule
