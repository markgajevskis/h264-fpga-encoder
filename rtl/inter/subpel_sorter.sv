// Copyright 2026 Mark Gajevskis
// SPDX-License-Identifier: Apache-2.0

// Select four nonzero whole-sample finalists by SAD on subsampled luma.
// Clear before each macroblock. Supply batches 0..35 in order, normally eight clocks apart.
// Two alternating slots absorb the varying batch sizes. There is no ready signal, so the
// next write slot must be free before a batch arrives.
// With empty slots a batch at x gives its first registered record at x+2. The sorter inserts
// one record per clock and keeps the earlier vector on equal SAD. The four offsets are final
// one clock after record 296, when list_final rises and stays high until clear or reset.
`default_nettype none

module subpel_sorter #(
    localparam int FINALISTS = 4
) (
    input  wire                        clk,
    input  wire                        rst,
    // Clear discards queued records and rankings.
    input  wire                        clear,
    // One batch holds up to nine 14-bit SADs, first entry in the low bits.
    input  wire                        dec_valid,
    input  wire [5:0]                  dec_batch,
    input  wire [125:0]                dec_sads,
    // Signed offsets in rank order, best in the low bits.
    output logic                       list_final,
    output logic [FINALISTS*6-1:0]     fin_dx,
    output logic [FINALISTS*4-1:0]     fin_dy
);
    logic rec_valid;            // an insertion attempt
    logic [8:0] rec_index;
    logic [13:0] rec_sad;
    localparam int K = FINALISTS;

    (* keep = "true" *) logic rst_q;
    always_ff @(posedge clk) rst_q <= rst;

    // ---- Batch slots ----
    // Each vertical offset from -4 to 4 has four batches starting at dx = -16, -8, 0 and 8.
    logic [13:0]      slot_sad [2][9];
    logic [5:0]       slot_batch [2];
    logic [3:0]       slot_ptr [2];
    logic [3:0]       slot_end [2];
    logic [1:0]       slot_busy;
    logic             wr_sel_q, rd_sel_q;

    // Skip (0,0) in batch 18 because it gets a separate full SAD. Include dx = 16 once per row.
    wire [3:0] in_start = (dec_batch == 6'd18) ? 4'd1 : 4'd0;
    wire [3:0] in_end = (dec_batch[1:0] == 2'd3) ? 4'd8 : 4'd7;

    wire        emit = slot_busy[rd_sel_q];
    wire [3:0]  emit_ptr = slot_ptr[rd_sel_q];
    wire [5:0]  emit_batch = slot_batch[rd_sel_q];
    wire        emit_last = emit_ptr == slot_end[rd_sel_q];
    wire [13:0] emit_sad = slot_sad[rd_sel_q][emit_ptr];

    logic [8:0] next_index_q;
    logic signed [5:0] rec_dx;
    logic signed [3:0] rec_dy;

    always_ff @(posedge clk) begin
        if (rst_q || clear) begin
            for (int s = 0; s < 2; s++) begin
                for (int e = 0; e < 9; e++) slot_sad[s][e] <= '0;
                slot_batch[s] <= '0;
                slot_ptr[s] <= '0;
                slot_end[s] <= '0;
            end
            slot_busy <= 2'b00;
            wr_sel_q <= 1'b0;
            rd_sel_q <= 1'b0;
            next_index_q <= 9'd1;
            rec_valid <= 1'b0;
            rec_index <= '0;
            rec_sad <= '0;
            rec_dx <= '0;
            rec_dy <= '0;
        end else begin
            rec_valid <= emit;
            if (emit) begin
                rec_index <= next_index_q;
                rec_sad <= emit_sad;
                rec_dx <= 6'((emit_ptr == 4'd8) ? 16 : 8 * int'(emit_batch[1:0]) - 16 + int'(emit_ptr));
                rec_dy <= 4'(int'(emit_batch[5:2]) - 4);
                next_index_q <= next_index_q + 9'd1;
                slot_ptr[rd_sel_q] <= emit_ptr + 4'd1;
                if (emit_last) begin
                    slot_busy[rd_sel_q] <= 1'b0;
                    rd_sel_q <= !rd_sel_q;
                end
            end
            if (dec_valid) begin
                for (int e = 0; e < 9; e++) slot_sad[wr_sel_q][e] <= dec_sads[14*e +: 14];
                slot_batch[wr_sel_q] <= dec_batch;
                slot_ptr[wr_sel_q] <= in_start;
                slot_end[wr_sel_q] <= in_end;
                slot_busy[wr_sel_q] <= 1'b1;
                wr_sel_q <= !wr_sel_q;
            end
        end
    end

    // ---- Insertion sorter ----
    // Entries with SAD <= the incoming SAD keep their places. Insert at the first other position
    // and shift the rest down by one, dropping the last entry.
    logic [13:0]       ent_sad [K];
    logic signed [5:0] ent_dx [K];
    logic signed [3:0] ent_dy [K];
    logic [K-1:0]      ent_valid;
    logic [K-1:0]      le;

    always_comb begin
        for (int k = 0; k < K; k++) le[k] = ent_valid[k] && (ent_sad[k] <= rec_sad);
    end

    for (genvar k = 0; k < K; k++) begin : g_ent
        logic              prev_le, prev_valid;
        logic [13:0]       prev_sad;
        logic signed [5:0] prev_dx;
        logic signed [3:0] prev_dy;

        if (k == 0) begin : g_head
            assign prev_le = 1'b1;
            assign prev_valid = 1'b0;
            assign prev_sad = '0;
            assign prev_dx = '0;
            assign prev_dy = '0;
        end else begin : g_tail
            assign prev_le = le[k-1];
            assign prev_valid = ent_valid[k-1];
            assign prev_sad = ent_sad[k-1];
            assign prev_dx = ent_dx[k-1];
            assign prev_dy = ent_dy[k-1];
        end

        always_ff @(posedge clk) begin
            if (rst_q || clear) begin
                ent_sad[k] <= '0;
                ent_dx[k] <= '0;
                ent_dy[k] <= '0;
                ent_valid[k] <= 1'b0;
            end else if (rec_valid && !le[k]) begin
                if (prev_le) begin
                    ent_sad[k] <= rec_sad;
                    ent_dx[k] <= rec_dx;
                    ent_dy[k] <= rec_dy;
                    ent_valid[k] <= 1'b1;
                end else begin
                    ent_sad[k] <= prev_sad;
                    ent_dx[k] <= prev_dx;
                    ent_dy[k] <= prev_dy;
                    ent_valid[k] <= prev_valid;
                end
            end
        end
    end

    always_ff @(posedge clk) begin
        if (rst_q || clear) list_final <= 1'b0;
        else if (rec_valid && rec_index == 9'd296) list_final <= 1'b1;
    end

    for (genvar k = 0; k < K; k++) begin : g_out
        assign fin_dx[6*k +: 6] = ent_dx[k];
        assign fin_dy[4*k +: 4] = ent_dy[k];
    end

`ifndef SYNTHESIS
    // Check batch bounds, slot availability, progress and the record count.
    always_ff @(posedge clk) begin
        if (!rst && !rst_q && !clear) begin
            if (dec_valid && slot_busy[wr_sel_q])
                $fatal(1, "subpel_sorter: no free slot for batch %0d", dec_batch);
            if (dec_valid && dec_batch > 6'd35)
                $fatal(1, "subpel_sorter: batch %0d out of 0 .. 35", dec_batch);
            if (slot_busy != 2'b00 && !emit)
                $fatal(1, "subpel_sorter: a slot holds records but none is emitted");
            if (rec_valid && rec_index > 9'd296)
                $fatal(1, "subpel_sorter: more than 296 records");
        end
    end
`endif
endmodule

`default_nettype wire
