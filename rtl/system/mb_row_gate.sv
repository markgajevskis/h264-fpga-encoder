// Copyright 2026 Mark Gajevskis
// SPDX-License-Identifier: Apache-2.0

// Delay source requests until the adapter can safely prefetch two macroblocks ahead.
// At picture start the adapter can fetch the first two macroblocks. Wait for prime_ok
// before starting it. A grant for macroblock k lets it fetch k+2, up to the picture end.
// P pictures also require the reference window for each of these rows.
//
// Hold the request and coordinates through delivery. The gate passes the request in
// the clock that enough rows are ready. Delivery of the last macroblock of a row
// pulses release one clock later. The reference cache retains the next row's search margin.
`default_nettype none
module mb_row_gate #(
    parameter int W_MBS = 80,
    parameter int H_MBS = 45,
    localparam int MB_X_W = ($clog2(W_MBS) > 1) ? $clog2(W_MBS) : 1,
    localparam int MB_Y_W = ($clog2(H_MBS) > 1) ? $clog2(H_MBS) : 1
) (
    input  wire              clk,
    input  wire              rst,
    input  wire              frame_is_p,
    // Raster request from the core.
    input  wire              core_src_req,
    input  wire [MB_X_W-1:0] core_src_mb_x,
    input  wire [MB_Y_W-1:0] core_src_mb_y,
    // Request to the source adapter and delivery back to the core.
    output wire              adapter_src_req,
    input  wire              adapter_src_valid,
    // Counts of complete macroblock rows from the top of the picture.
    input  wire [MB_Y_W:0]   src_rows_ready,
    input  wire [MB_Y_W:0]   ref_rows_ready,
    output wire              prime_ok,
    output logic             src_row_release,
    output logic             ref_row_release
);
    // ---- Rows needed after this grant ----
    // Two macroblocks ahead can be in the following row.
    logic [MB_Y_W+1:0] need;
    always_comb begin
        int adv;
        if (int'(core_src_mb_x) + 2 >= W_MBS) adv = 1;
        else                                  adv = 0;
        need = (int'(core_src_mb_y) + adv + 1 > H_MBS) ? (MB_Y_W+2)'(H_MBS)
                                                       : (MB_Y_W+2)'(int'(core_src_mb_y) + adv + 1);
    end

    wire src_ok = (MB_Y_W+2)'(src_rows_ready) >= need;
    wire ref_ok = !frame_is_p || (MB_Y_W+2)'(ref_rows_ready) >= need;
    assign adapter_src_req = core_src_req && src_ok && ref_ok;

    assign prime_ok = int'(src_rows_ready) >= 1
                      && (!frame_is_p || int'(ref_rows_ready) >= 1);

    // ---- Row release ----
    // At delivery the source is in a slot and any motion search for this macroblock is complete.
    always_ff @(posedge clk) begin
        if (rst) begin
            src_row_release <= 1'b0;
            ref_row_release <= 1'b0;
        end else begin
            src_row_release <= adapter_src_valid && int'(core_src_mb_x) == W_MBS-1;
            ref_row_release <= adapter_src_valid && int'(core_src_mb_x) == W_MBS-1
                               && frame_is_p;
        end
    end
endmodule
`default_nettype wire
