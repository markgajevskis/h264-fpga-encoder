// Copyright 2026 Mark Gajevskis
// SPDX-License-Identifier: Apache-2.0

// Two banks hold quantised levels so the tail can fill one while the entropy coder reads the other.
// Level i occupies lane i modulo 4 and row floor(i/4). Luma uses 0..255, chroma AC uses 256..375,
// and separate luma and chroma DC levels use 376..391 and 392..399 respectively.
//
// Both ports read every clock and return data one clock later. A write returns the prior contents.
// Pulse handoff with port A idle. The ports exchange banks on that edge. Wait until the clock after
// entropy_release before another handoff: an earlier one does not exchange the banks. A write in the
// clock of a handoff is lost in both cases.

module qlevel_bank (
    input  logic        clk,
    input  logic        rst,

    // The tail hands over a full bank and the entropy coder releases it after use.
    input  logic        handoff,
    input  logic        entropy_release,

    // Tail access can span two rows because chroma AC groups contain 15 levels each.
    input  logic        a_we,             // beat qualifier for the write path
    input  logic [3:0]  a_lane_we,        // per-slice write enables
    input  logic [6:0]  a_row  [4],       // independent per-slice rows
    input  logic signed [15:0] a_wdata [4],
    input  logic        a_rd,  // Marks a replay read for the handoff check.
    output logic signed [15:0] a_rdata [4],

    // The entropy coder selects one level per clock.
    input  logic [8:0]  b_index,          // 0..399
    output logic signed [15:0] b_rdata,

    // Reports a handoff during port A activity or before the release. Reset and release clear the
    // flag, a release even in the clock of such a handoff.
    output logic        ownership_violation_q
);

    // ---- Bank selection ----
    // A write on the handoff edge would address the outgoing bank, so suppress it.
    logic bank_a_q;
    logic pending_q;  // 1 while a handed-off bank awaits entropy_release

    wire a_we_active           = a_we && (|a_lane_we);
    wire coincident_violation  = handoff && (a_we_active || a_rd);
    wire double_handoff_violation = handoff && pending_q;
    wire violation_event       = coincident_violation || double_handoff_violation;
    wire suppress_write        = coincident_violation;

    always_ff @(posedge clk) begin
        if (rst) begin
            bank_a_q  <= 1'b0;
            pending_q <= 1'b0;
        end else if (handoff && !pending_q) begin
            bank_a_q  <= ~bank_a_q;
            pending_q <= 1'b1;
        end else if (entropy_release) begin
            pending_q <= 1'b0;
        end
    end

    always_ff @(posedge clk) begin
        if (rst)
            ownership_violation_q <= 1'b0;
        else if (entropy_release)
            ownership_violation_q <= 1'b0;
        else if (violation_event)
            ownership_violation_q <= 1'b1;
    end

    // ---- Four dual-port memories ----
    // The high address bit selects one of two banks of 128 rows.
    (* ram_style = "block" *) logic signed [15:0] ql_mem0 [0:255];
    (* ram_style = "block" *) logic signed [15:0] ql_mem1 [0:255];
    (* ram_style = "block" *) logic signed [15:0] ql_mem2 [0:255];
    (* ram_style = "block" *) logic signed [15:0] ql_mem3 [0:255];

    // a_rd does not gate the read port.
    always_ff @(posedge clk) begin
        a_rdata[0] <= ql_mem0[{bank_a_q, a_row[0]}];
        if (a_lane_we[0] && a_we && !suppress_write)
            ql_mem0[{bank_a_q, a_row[0]}] <= a_wdata[0];
    end

    always_ff @(posedge clk) begin
        a_rdata[1] <= ql_mem1[{bank_a_q, a_row[1]}];
        if (a_lane_we[1] && a_we && !suppress_write)
            ql_mem1[{bank_a_q, a_row[1]}] <= a_wdata[1];
    end

    always_ff @(posedge clk) begin
        a_rdata[2] <= ql_mem2[{bank_a_q, a_row[2]}];
        if (a_lane_we[2] && a_we && !suppress_write)
            ql_mem2[{bank_a_q, a_row[2]}] <= a_wdata[2];
    end

    always_ff @(posedge clk) begin
        a_rdata[3] <= ql_mem3[{bank_a_q, a_row[3]}];
        if (a_lane_we[3] && a_we && !suppress_write)
            ql_mem3[{bank_a_q, a_row[3]}] <= a_wdata[3];
    end

    // Port B reads every lane before muxing, so each memory has exactly
    // two synchronous ports. Delay only the selector alongside these reads.
    wire [6:0] b_row = b_index[8:2];
    wire       b_bank = ~bank_a_q;
    logic [1:0] b_slice_q;
    logic signed [15:0] b_lane_q [4];

    always_ff @(posedge clk) begin
        b_lane_q[0] <= ql_mem0[{b_bank, b_row}];
        b_lane_q[1] <= ql_mem1[{b_bank, b_row}];
        b_lane_q[2] <= ql_mem2[{b_bank, b_row}];
        b_lane_q[3] <= ql_mem3[{b_bank, b_row}];
        b_slice_q <= b_index[1:0];
    end

    always_comb begin
        case (b_slice_q)
            2'd0: b_rdata = b_lane_q[0];
            2'd1: b_rdata = b_lane_q[1];
            2'd2: b_rdata = b_lane_q[2];
            2'd3: b_rdata = b_lane_q[3];
        endcase
    end
endmodule
