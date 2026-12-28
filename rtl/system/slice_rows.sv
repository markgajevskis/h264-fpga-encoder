// Copyright 2026 Mark Gajevskis
// SPDX-License-Identifier: Apache-2.0

// Plan whole-row slices and the moving band of intra macroblocks. The search adapter
// supplies the current row and pulses advance on its last grant. The search flags
// advance on that edge. The two lookahead flags settle one clock later, before any grant.
// Keep the row settings stable from frame_start through the picture. The recovery count
// settles during prefetch, at most 16 clocks after frame_start.

`default_nettype none

module slice_rows #(
    parameter int H_MBS = 45,
    localparam int MB_Y_W = $clog2(H_MBS)
) (
    input  wire                    clk,
    input  wire                    rst,
    input  wire                    frame_start,
    input  wire                    frame_is_p,
    input  wire [9:0]              frame_slice_rows,
    input  wire [9:0]              frame_refresh_rows,
    input  wire [MB_Y_W-1:0]       mb_y,
    input  wire                    advance,
    output slice_rows_pkg::row_flags_t flags,
    output logic                   cycle_start,
    output logic [4:0]             recovery_count
);
    localparam logic [10:0] HEIGHT = 11'(H_MBS);
    logic [9:0] band_begin_q;
    logic [10:0] band_end_q;
    logic [9:0] rows_left_q;
    wire active = frame_is_p && frame_refresh_rows != 0;
    wire [9:0] first = active && band_end_q < HEIGHT ? band_end_q[9:0] : 10'd0;
    wire [10:0] next_y = 11'(mb_y) + 11'd1;
    wire below = next_y == band_end_q && next_y < HEIGHT;

    // The exclusive end also gives the next picture's starting position. A sum past
    // the bottom has the same effect as an end exactly at the picture height.
    always_ff @(posedge clk) begin
        if (rst) begin
            band_begin_q <= '0;
            band_end_q <= '0;
            rows_left_q <= '0;
            flags <= '0;
            cycle_start <= 1'b0;
        end else if (frame_start) begin
            band_begin_q <= first;
            band_end_q <= active ? {1'b0, first} + {1'b0, frame_refresh_rows} : 11'd0;
            cycle_start <= active && first == 0;
            rows_left_q <= frame_slice_rows;
            flags.slice_start <= 1'b1;
            flags.refresh <= active && first == 0;
            flags.limit_mv <= first == 1;
            flags.unfiltered_top <= 1'b0;
            flags.slice_end <= 1'b0;
            flags.unfiltered_next <= 1'b0;
        end else begin
            flags.slice_end <= rows_left_q == 1 || below || next_y == HEIGHT;
            flags.unfiltered_next <= below;
            if (advance) begin
                // An extra boundary below the band leaves the regular spacing intact.
                if (rows_left_q <= 1) rows_left_q <= frame_slice_rows;
                else rows_left_q <= rows_left_q - 1'b1;
                flags.slice_start <= flags.slice_end;
                flags.refresh <= next_y >= {1'b0, band_begin_q} && next_y < band_end_q;
                flags.limit_mv <= next_y + 11'd1 == {1'b0, band_begin_q};
                flags.unfiltered_top <= flags.unfiltered_next;
            end
        end
    end

    // Count complete bands before the final one. Saturate at 16 to omit the SEI
    // when the count cannot be represented within a frame number cycle.
    logic [10:0] covered_q;
    always_ff @(posedge clk) begin
        if (rst || frame_start) begin
            covered_q <= {1'b0, frame_refresh_rows};
            recovery_count <= '0;
        end else if (cycle_start && covered_q < HEIGHT && !recovery_count[4]) begin
            covered_q <= covered_q + {1'b0, frame_refresh_rows};
            recovery_count <= recovery_count + 1'b1;
        end
    end
endmodule

`default_nettype wire
