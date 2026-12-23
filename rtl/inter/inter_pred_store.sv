// Copyright 2026 Mark Gajevskis
// SPDX-License-Identifier: Apache-2.0

// Replay 96 four-sample prediction words (64 Y, 16 Cb, 16 Cr) from a one-clock memory.
// Hold slot from one clock before start through the last transfer. Pulse start while idle.
// Beat 0 is valid one clock after start. The last transfer produces a done pulse one clock later.
`default_nettype none
module inter_pred_store (
    input  wire        clk,
    input  wire        rst,
    // Prefetch word zero while idle. During a stall reread the following word and hold the output.
    input  wire        slot,
    output wire [7:0]  pred_rd_addr,
    input  wire [31:0] pred_rd_data,
    // Each pred_valid and pred_ready transfer advances one word. Lane 0 takes the low byte.
    input  wire        start,
    input  wire        pred_ready,
    output wire        pred_valid,
    output wire [1:0]  pred_plane,
    output wire [7:0]  pred_px [4],
    output logic [6:0] pred_beat_next,
    output logic       done
);
    logic [6:0] beat_q;
    logic active_q;
    logic [31:0] pixels_q;
    logic [6:0] read_word;

    assign pred_valid = active_q;
    assign pred_plane = (beat_q < 7'd64) ? 2'd0 :
                        (beat_q < 7'd80) ? 2'd1 : 2'd2;
    assign pred_rd_addr = {slot, read_word};
    for (genvar lane = 0; lane < 4; lane++) begin : g_pixels
        assign pred_px[lane] = pixels_q[lane*8 +: 8];
    end

    always_comb begin
        read_word = 7'd0;
        if (active_q) begin
            if (beat_q == 7'd95)
                read_word = 7'd0;
            else    // at the end also word 96, whose data are not used
                read_word = beat_q + (pred_ready ? 7'd2 : 7'd1);
        end else if (start) begin
            read_word = 7'd1;
        end
    end

    always_comb begin
        pred_beat_next = beat_q;
        if (start)
            pred_beat_next = 7'd0;
        else if (active_q && pred_ready && (beat_q != 7'd95))
            pred_beat_next = beat_q + 7'd1;
        if (rst)
            pred_beat_next = 7'd0;
    end

    always_ff @(posedge clk) begin
        if (rst) begin
            beat_q <= 7'd0;
            active_q <= 1'b0;
            pixels_q <= 32'd0;
            done <= 1'b0;
        end else begin
            done <= 1'b0;
            if (start) begin
                beat_q <= 7'd0;
                active_q <= 1'b1;
                pixels_q <= pred_rd_data;
            end else if (active_q && pred_ready) begin
                if (beat_q == 7'd95) begin
                    active_q <= 1'b0;
                    done <= 1'b1;
                end else begin
                    beat_q <= beat_q + 7'd1;
                    pixels_q <= pred_rd_data;
                end
            end
`ifndef SYNTHESIS
            // Check that a replay finishes before the next start.
            if (start && active_q)
                $fatal(1, "inter_pred_store: restart while stream active");
`endif
        end
    end
endmodule
`default_nettype wire
