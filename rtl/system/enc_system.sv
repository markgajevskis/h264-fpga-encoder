// Copyright 2026 Mark Gajevskis
// SPDX-License-Identifier: Apache-2.0

// Encode 4:2:0 video as an H.264 Annex B stream using two external reference picture banks.
// A strip buffer supplies the source adapter. For P pictures the adapter searches a cached
// window of the last committed picture. The core codes macroblocks in raster order and
// sends filtered samples to the writer while the byte FIFO feeds the output.
//
// Present frame_start with frame_ready to queue one request, including identifiers,
// row counts, chroma QP offset, frame_drop, frame_gap and set_* values. Start with an IDR picture.
// Use an even macroblock width for aligned chroma reads. Input may run ahead of encoding. Send each pair of luma
// lines with the interleaved Cb/Cr line between them, two samples per beat, low byte first.
// Hold valid and payload until ready on both streams and on memory commands and data.
// Write responses last one clock and cannot wait. Returns follow command order per direction.
//
// The first complete strip and any required reference window allow prefetch to begin.
// The core waits for prefetch, completion of the preceding byte stream at the core and,
// when set_cbr is high, a starting QP. Latency depends on coding and stalls. picture_done
// pulses at reconstruction commit. The last output byte can transfer on either side of it.
`default_nettype none
module enc_system #(
    parameter int W_MBS = 80,
    parameter int H_MBS = 45,
    parameter logic [27:0] PIC0_BASE = 28'h000_0000,
    parameter logic [27:0] PIC1_BASE = 28'h020_0000,
    localparam int STRIP_LINES = 40,
    localparam int W = W_MBS * 16,
    localparam int H = H_MBS * 16,
    localparam int N_MBS = W_MBS * H_MBS,
    localparam int MB_X_W = ($clog2(W_MBS) > 1) ? $clog2(W_MBS) : 1,
    localparam int MB_Y_W = ($clog2(H_MBS) > 1) ? $clog2(H_MBS) : 1,
    localparam int MB_IDX_W = ($clog2(N_MBS) > 1) ? $clog2(N_MBS) : 1
) (
    input  wire               clk,
    input  wire               rst,
    // Picture request and identifiers.
    input  wire               frame_start,
    output wire               frame_ready,
    input  wire               frame_is_p,
    input  wire [9:0]         frame_slice_rows,     // Macroblock rows per slice, zero for no regular cuts.
    input  wire [9:0]         frame_refresh_rows,   // Intra rows per P picture, zero to stop the cycle.
    input  wire signed [4:0]  frame_chroma_qp_offset, // Sampled with the request, applied with a PPS.
    input  wire               frame_drop,           // Drop sparse unit levels in inter luma.
    input  wire [3:0]         frame_num,
    input  wire [3:0]         idr_pic_id,
    // Keep the QP stable until all requested pictures finish in memory and on the stream.
    input  wire [5:0]         base_qp,
    // Omitted source pictures, rate control enable, byte budgets and row QP bounds.
    input  wire [7:0]         frame_gap,
    input  wire               set_cbr,
    input  wire [23:0]        set_mean,
    input  wire [23:0]        set_p_target,
    input  wire [23:0]        set_idr_target,
    input  wire [23:0]        set_buf,
    input  wire [5:0]         set_qp_min,
    input  wire [5:0]         set_qp_max,
    // rc_reset applies to the next accepted request. st_clear clears event counts and peak fullness.
    input  wire               rc_reset,
    input  wire               st_clear,
    // AXI4-Stream input. Mark picture start with s_tuser and each line end with s_tlast.
    input  wire               s_tvalid,
    output wire               s_tready,
    input  wire [15:0]        s_tdata,
    input  wire               s_tuser,
    input  wire               s_tlast,
    // AXI4-Stream Annex B bytes. m_tlast marks the end of each access unit.
    output wire               m_tvalid,
    input  wire               m_tready,
    output wire [7:0]         m_tdata,
    output wire               m_tlast,
    // Memory commands use byte addresses and lengths in beats minus one.
    output wire               mem_cmd_valid,
    input  wire               mem_cmd_ready,
    output wire               mem_cmd_we,
    output wire [27:0]        mem_cmd_addr,
    output wire [7:0]         mem_cmd_len,
    output wire               mem_wdata_valid,
    input  wire               mem_wdata_ready,
    output wire [127:0]       mem_wdata,
    output wire [15:0]        mem_wstrb,
    output wire               mem_wlast,
    input  wire               mem_wresp_valid,
    input  wire               mem_rdata_valid,
    output wire               mem_rdata_ready,
    input  wire [127:0]       mem_rdata,
    input  wire               mem_rlast,
    // Reconstruction completion, timing and fault bits.
    output wire               picture_done,
    output logic [23:0]       picture_cycles,
    output logic              picture_cycles_valid,
    output logic [15:0]       max_mb_cycles,
    output wire [15:0]        commit_count,
    output wire [7:0]         fault_vec,
    output logic [23:0]       boundary_cycles,
    output logic              boundary_cycles_valid,
    // Virtual buffer, picture size, QPs and saturating event counts.
    output wire [23:0]        st_f,
    output wire [23:0]        st_f_hwm,
    output wire [23:0]        st_pic_bytes,
    output wire [23:0]        st_target,
    output wire [5:0]         st_start_qp,
    output wire [5:0]         st_qp_lo,
    output wire [5:0]         st_qp_hi,
    output wire [15:0]        st_rows_at_max,
    output wire [15:0]        st_guard,
    output wire [15:0]        st_overflow
);
    wire p_decided;
    localparam int YA = $clog2(W * H);
    localparam int CA = $clog2((W/2) * (H/2));
    localparam int REF_AW = ($clog2(W*H*3/8) > 1) ? $clog2(W*H*3/8) : 1;
    localparam int X_W = ($clog2(W) > 1) ? $clog2(W) : 1;
    localparam int Y_W = ($clog2(H) > 1) ? $clog2(H) : 1;

    // ---- Picture sequencer ----
    // Hold one pending request while the current picture waits for strips, primes the
    // adapter and runs to commit. Remember short completion pulses across independent waits.
    typedef enum logic [1:0] {SQ_IDLE, SQ_WAIT, SQ_PRIME, SQ_RUN} sq_t;
    sq_t sq;
    logic pend_v, pend_is_p, cur_is_p, pend_drop, cur_drop;
    logic [3:0] pend_frame_num, pend_idr_pic_id, cur_frame_num, cur_idr_pic_id;
    logic src_frame_start, enc_frame_start;
    wire  prime_done, prime_ok, commit_pulse, writer_ref_valid;
    wire  core_done;

    // Copy the pending settings together so the controller sees stable inputs throughout setup.
    logic       pend_cbr, pend_rc_reset, cur_cbr, cur_rc_reset, rst_req;
    logic [7:0] pend_gap, cur_gap;
    logic signed [4:0] pend_offset, cur_offset;
    logic [9:0] pend_slice_rows, pend_refresh_rows, cur_slice_rows, cur_refresh_rows;
    logic [23:0] pend_mean, pend_p_target, pend_idr_target, pend_buf;
    logic [23:0] cur_mean, cur_p_target, cur_idr_target, cur_buf;
    logic [5:0] pend_qp_min, pend_qp_max, cur_qp_min, cur_qp_max;
    typedef enum logic [1:0] {RP_NONE, RP_NEED, RP_RST, RP_STARTED} rp_t;
    rp_t  rp;
    logic done_seen;            // the core's done since the last enc_frame_start
    logic prime_seen;           // the adapter's prime_done pulse came in SQ_PRIME
    logic rc_pic_start, rc_reset_q;
    wire  rc_start_ready, rc_update_done;
    // pic_cbr follows the sequencer. core_cbr follows core starts so late bytes go to
    // the right picture. last_cbr records whether the controller can continue without reset.
    wire  pic_cbr = cur_cbr;
    logic core_cbr, last_cbr;

    assign frame_ready = !pend_v;

    always_ff @(posedge clk) begin
        if (rst) begin
            sq <= SQ_IDLE; pend_v <= 1'b0;
            pend_is_p <= 1'b0; pend_frame_num <= '0; pend_idr_pic_id <= '0;
            cur_is_p <= 1'b0; cur_frame_num <= '0; cur_idr_pic_id <= '0;
            src_frame_start <= 1'b0; enc_frame_start <= 1'b0;
            pend_cbr <= 1'b0; pend_rc_reset <= 1'b0; pend_gap <= '0;
            pend_drop <= 1'b0; cur_drop <= 1'b0;
            pend_offset <= '0; cur_offset <= '0;
            pend_slice_rows <= '0; pend_refresh_rows <= '0;
            cur_slice_rows <= '0; cur_refresh_rows <= '0;
            pend_mean <= '0; pend_p_target <= '0; pend_idr_target <= '0; pend_buf <= '0;
            pend_qp_min <= '0; pend_qp_max <= '0;
            cur_cbr <= 1'b0; cur_rc_reset <= 1'b0; cur_gap <= '0;
            cur_mean <= '0; cur_p_target <= '0; cur_idr_target <= '0; cur_buf <= '0;
            cur_qp_min <= '0; cur_qp_max <= '0;
            rst_req <= 1'b0;
            rp <= RP_NONE; done_seen <= 1'b1; prime_seen <= 1'b0;
            core_cbr <= 1'b0; last_cbr <= 1'b0;
            rc_pic_start <= 1'b0; rc_reset_q <= 1'b0;
        end else begin
            src_frame_start <= 1'b0;
            enc_frame_start <= 1'b0;
            rc_pic_start <= 1'b0;
            rc_reset_q <= 1'b0;
            if (core_done) done_seen <= 1'b1;
            // Remember prime_done if the core or rate controller needs more time.
            if (sq == SQ_PRIME && prime_done && !src_frame_start) prime_seen <= 1'b1;
            if (frame_start && !pend_v) begin
                pend_v <= 1'b1; pend_is_p <= frame_is_p; pend_drop <= frame_drop;
                pend_frame_num <= frame_num; pend_idr_pic_id <= idr_pic_id;
                pend_cbr <= set_cbr; pend_gap <= frame_gap;
                pend_offset <= frame_chroma_qp_offset;
                pend_slice_rows <= frame_slice_rows; pend_refresh_rows <= frame_refresh_rows;
                pend_mean <= set_mean; pend_p_target <= set_p_target;
                pend_idr_target <= set_idr_target; pend_buf <= set_buf;
                pend_qp_min <= set_qp_min; pend_qp_max <= set_qp_max;
                pend_rc_reset <= rst_req || rc_reset;
                rst_req <= 1'b0;
            end else if (rc_reset) begin
                rst_req <= 1'b1;
            end
            unique case (sq)
                SQ_IDLE: if (pend_v) begin
                    cur_is_p <= pend_is_p; cur_drop <= pend_drop;
                    cur_frame_num <= pend_frame_num;
                    cur_idr_pic_id <= pend_idr_pic_id;
                    cur_cbr <= pend_cbr; cur_rc_reset <= pend_rc_reset; cur_gap <= pend_gap;
                    cur_offset <= pend_offset;
                    cur_slice_rows <= pend_slice_rows; cur_refresh_rows <= pend_refresh_rows;
                    cur_mean <= pend_mean; cur_p_target <= pend_p_target;
                    cur_idr_target <= pend_idr_target; cur_buf <= pend_buf;
                    cur_qp_min <= pend_qp_min; cur_qp_max <= pend_qp_max;
                    pend_v <= 1'b0;
                    rp <= pend_cbr ? RP_NEED : RP_NONE;
                    sq <= SQ_WAIT;
                end
                SQ_WAIT: if (prime_ok && (!cur_is_p || writer_ref_valid)) begin
                    src_frame_start <= 1'b1;
                    sq <= SQ_PRIME;
                end
                // Constant QP can schedule the start as soon as core_done rises. With rate
                // control, wait for the slice QP and ignore start_ready during rc_pic_start.
                SQ_PRIME: if ((prime_done || prime_seen) && !src_frame_start &&
                              (pic_cbr ? (done_seen && rp == RP_STARTED && !rc_pic_start &&
                                          rc_start_ready)
                                       : (done_seen || core_done))) begin
                    enc_frame_start <= 1'b1;
                    done_seen <= 1'b0;
                    prime_seen <= 1'b0;
                    rp <= RP_NONE;
                    core_cbr <= pic_cbr;
                    last_cbr <= pic_cbr;
                    sq <= SQ_RUN;
                end
                SQ_RUN: if (commit_pulse) sq <= SQ_IDLE;
            endcase
            // ---- Controller setup ----
            // Work in parallel with source prefetch. Wait for the previous byte count and
            // controller update. Reset history on request and on entry to rate control.
            unique case (rp)
                RP_NEED: if ((sq == SQ_WAIT || sq == SQ_PRIME) && done_seen && rc_update_done) begin
                    if (cur_rc_reset || !last_cbr) begin
                        rc_reset_q <= 1'b1;
                        cur_rc_reset <= 1'b0;
                        last_cbr <= 1'b1;   // the controller continues from this reset
                        rp <= RP_RST;
                    end else begin
                        rc_pic_start <= 1'b1;
                        rp <= RP_STARTED;
                    end
                end
                // update_done falls in the clock after the rc_reset pulse.
                RP_RST: rp <= RP_NEED;
                default: ;
            endcase
        end
    end

    // ---- Video input ----
    // Check source reads from adapter startup through commit.
    wire              ry_valid, rc_valid, rc_is_cr;
    wire [YA-1:0]     ry_addr;
    wire [CA-1:0]     rc_addr;
    wire [15:0]       ry_data;
    wire [7:0]        rc_data;
    wire [MB_Y_W:0]   src_rows_ready;
    wire              src_row_release, strip_fault;

    vid_in_strip_buffer #(.W_MBS(W_MBS), .H_MBS(H_MBS), .STRIP_LINES(STRIP_LINES)) u_strip (
        .clk(clk), .rst(rst),
        .s_tvalid(s_tvalid), .s_tready(s_tready), .s_tdata(s_tdata),
        .s_tuser(s_tuser), .s_tlast(s_tlast),
        .ry_valid(ry_valid), .ry_addr(ry_addr), .ry_data(ry_data),
        .rc_valid(rc_valid), .rc_is_cr(rc_is_cr), .rc_addr(rc_addr), .rc_data(rc_data),
        .src_rows_ready(src_rows_ready), .src_row_release(src_row_release),
        .rd_check((sq == SQ_PRIME && !src_frame_start) || sq == SQ_RUN),
        .fault(strip_fault)
    );

    // ---- Source delivery and motion search ----
    // Before granting macroblock k, check that prefetch can reach k+2. The last grant
    // of a row releases the strip and, for P pictures, advances the reference window.
    wire enc_src_req, gated_src_req, adapter_src_valid;
    wire [MB_X_W-1:0] enc_src_mb_x;
    wire [MB_Y_W-1:0] enc_src_mb_y;
    wire [MB_IDX_W-1:0] enc_src_mb_idx;
    wire [MB_Y_W:0] ref_rows_ready;
    wire ref_row_release;

    mb_row_gate #(.W_MBS(W_MBS), .H_MBS(H_MBS)) u_gate (
        .clk(clk), .rst(rst), .frame_is_p(cur_is_p),
        .core_src_req(enc_src_req), .core_src_mb_x(enc_src_mb_x),
        .core_src_mb_y(enc_src_mb_y), .adapter_src_req(gated_src_req),
        .adapter_src_valid(adapter_src_valid),
        .src_rows_ready(src_rows_ready), .ref_rows_ready(ref_rows_ready),
        .prime_ok(prime_ok), .src_row_release(src_row_release),
        .ref_row_release(ref_row_release)
    );

    wire [1:0] src_slot, src_release_slot;
    wire [8:0] src_rd_addr;
    wire [31:0] src_rd_data;
    wire src_release;
    wire pred_release, pred_release_slot;
    wire src_pred_slot;
    wire [7:0] pred_rd_addr;
    wire [31:0] pred_rd_data;
    wire src_candidate;
    slice_rows_pkg::row_flags_t src_flags;
    wire cycle_start;
    wire [4:0] recovery_count;
    wire signed [15:0] src_mv_l0_x_qpel, src_mv_l0_y_qpel;
    wire [5:0] src_requested_qp;
    wire [16:0] src_p16_y_sad;
    wire ref_rd_valid, ref_rd_data_valid;
    wire [REF_AW-1:0] ref_rd_addr;
    wire [127:0] ref_rd_beat;
    wire signed [7:0] mv_query_left_mv_x;
    wire signed [5:0] mv_query_left_mv_y;
    wire source_order_fault, adapter_fault;

    // The search weights vector bits with lambda for the requested QP. Use the picture
    // being prepared by the adapter, even while the core finishes the preceding picture.
    wire [5:0] rc_slice_qp, rc_mb_qp;
    wire       rc_mb_qp_valid;
    logic [5:0] lambda_base_qp_q;
    always_ff @(posedge clk) begin
        if (rst) lambda_base_qp_q <= 6'd30;
        else if (src_frame_start) lambda_base_qp_q <= base_qp;
    end
    wire [5:0] lambda_qp       = pic_cbr ? rc_mb_qp : lambda_base_qp_q;
    wire       lambda_qp_valid = pic_cbr ? rc_mb_qp_valid : 1'b1;

    wire [MB_X_W-1:0] mv_query_mb_x;
    wire mv_query_has_top;
    wire signed [15:0] mv_query_mvp_x, mv_query_mvp_y;
    ref_mb_source_stream #(.W_MBS(W_MBS), .H_MBS(H_MBS)) u_pred_source (
        .mv_query_mb_x(mv_query_mb_x), .mv_query_has_top(mv_query_has_top),
        .mv_query_mvp_x(mv_query_mvp_x), .mv_query_mvp_y(mv_query_mvp_y),
        .mv_query_left_mv_x(mv_query_left_mv_x), .mv_query_left_mv_y(mv_query_left_mv_y),
        .clk(clk), .rst(rst), .frame_start(src_frame_start),
        .frame_is_p(cur_is_p),
        .frame_slice_rows(cur_slice_rows), .frame_refresh_rows(cur_refresh_rows),
        .base_qp(base_qp),
        .lambda_qp(lambda_qp), .lambda_qp_valid(lambda_qp_valid),
        .reference_valid(writer_ref_valid),
        .src_req(gated_src_req),
        .src_mb_x(enc_src_mb_x), .src_mb_y(enc_src_mb_y), .src_mb_idx(enc_src_mb_idx),
        .src_valid(adapter_src_valid),
        .src_slot(src_slot), .src_rd_addr(src_rd_addr), .src_rd_data(src_rd_data),
        .src_release(src_release), .src_release_slot(src_release_slot),
        .pred_release(pred_release), .pred_release_slot(pred_release_slot),
        .p_decided(p_decided),
        .src_pred_slot(src_pred_slot),
        .pred_rd_addr(pred_rd_addr), .pred_rd_data(pred_rd_data),
        .src_flags(src_flags), .cycle_start(cycle_start), .recovery_count(recovery_count),
        .src_candidate(src_candidate),
        .src_mv_l0_x_qpel(src_mv_l0_x_qpel), .src_mv_l0_y_qpel(src_mv_l0_y_qpel),
        .src_requested_qp(src_requested_qp),
        .src_p16_y_sad(src_p16_y_sad),
        .ry_valid(ry_valid), .ry_addr(ry_addr), .ry_data(ry_data),
        .rc_valid(rc_valid), .rc_is_cr(rc_is_cr), .rc_addr(rc_addr), .rc_data(rc_data),
        .ref_rd_valid(ref_rd_valid), .ref_rd_addr(ref_rd_addr),
        .ref_rd_data_valid(ref_rd_data_valid),
        .ref_rd_beat(ref_rd_beat),
        .prime_done(prime_done),
        .source_order_fault(source_order_fault), .fault(adapter_fault)
    );

    // ---- Macroblock core ----
    // With rate control the controller supplies the macroblock QP and that of the first slice, whose
    // header signals the difference from the base QP. Later slices start with the QP the decoder has.
    // With constant QP the adapter supplies the macroblock QP.
    wire [5:0] core_requested_qp = core_cbr ? rc_mb_qp : src_requested_qp;
    wire signed [6:0] core_slice_qp_delta = core_cbr
        ? ($signed({1'b0, rc_slice_qp}) - $signed({1'b0, base_qp})) : 7'sd0;

    wire core_out_valid, entropy_hold, ownership_fault, deblock_fault;
    wire [7:0] core_out_data;
    wire final_valid, final_ready, final_frame_last;
    wire [1:0] final_plane;
    wire [X_W-1:0] final_x;
    wire [Y_W-1:0] final_y;
    wire [31:0] final_pixels;
    wire [3:0] final_keep;

    wire enc_stats_valid;
    wire [MB_IDX_W-1:0] enc_stats_mb_idx;
    wire [15:0] enc_stats_bits_header, enc_stats_bits_texture;

    enc_core #(.W_MBS(W_MBS), .H_MBS(H_MBS)) u_encoder (
        .mv_query_mb_x(mv_query_mb_x), .mv_query_has_top(mv_query_has_top),
        .mv_query_left_mv_x(mv_query_left_mv_x), .mv_query_left_mv_y(mv_query_left_mv_y),
        .mv_query_mvp_x(mv_query_mvp_x), .mv_query_mvp_y(mv_query_mvp_y),
        .clk(clk), .rst(rst), .frame_start(enc_frame_start),
        .frame_is_p(cur_is_p), .frame_drop(cur_drop), .frame_num(cur_frame_num),
        .frame_chroma_qp_offset(cur_offset),
        .qp(base_qp), .slice_qp_delta(core_slice_qp_delta), .requested_qp(core_requested_qp),
        .idr_pic_id(cur_idr_pic_id),
        .src_req(enc_src_req), .src_mb_x(enc_src_mb_x), .src_mb_y(enc_src_mb_y),
        .src_mb_idx(enc_src_mb_idx), .src_valid(adapter_src_valid),
        .src_slot(src_slot), .src_rd_addr(src_rd_addr), .src_rd_data(src_rd_data),
        .src_release(src_release), .src_release_slot(src_release_slot),
        .pred_release(pred_release), .pred_release_slot(pred_release_slot),
        .src_pred_slot(src_pred_slot),
        .pred_rd_addr(pred_rd_addr), .pred_rd_data(pred_rd_data),
        .src_flags(src_flags), .cycle_start(cycle_start), .recovery_count(recovery_count),
        .src_candidate(src_candidate),
        .src_mv_l0_x_qpel(src_mv_l0_x_qpel), .src_mv_l0_y_qpel(src_mv_l0_y_qpel),
        // The core compares the P16x16 candidate with intra and signals its decision to the search.
        .src_p16_y_sad(src_p16_y_sad),
        .p_decided(p_decided),
        .entropy_release_hold(entropy_hold),
        .out_valid(core_out_valid), .out_data(core_out_data), .done(core_done),
        .ownership_violation_q(ownership_fault),
        .final_recon_valid(final_valid), .final_recon_ready(final_ready),
        .final_recon_plane(final_plane), .final_recon_x(final_x),
        .final_recon_y(final_y), .final_recon_pixels(final_pixels),
        .final_recon_keep(final_keep), .final_recon_frame_last(final_frame_last),
        .deblock_fault(deblock_fault),
        .stats_valid(enc_stats_valid), .stats_mb_idx(enc_stats_mb_idx),
        .stats_bits_header(enc_stats_bits_header),
        .stats_bits_texture(enc_stats_bits_texture)
    );

    // ---- Reconstruction and byte outputs ----
    // Two registers isolate the deblocking handshake from the writer's address calculation.
    localparam int FW = 2 + X_W + Y_W + 32 + 4 + 1;
    wire            wr_valid, wr_ready, wr_last;
    wire [1:0]      wr_plane;
    wire [X_W-1:0]  wr_x;
    wire [Y_W-1:0]  wr_y;
    wire [31:0]     wr_pixels;
    wire [3:0]      wr_keep;
    reg_slice2 #(.WIDTH(FW)) u_final_slice (
        .clk(clk), .rst(rst),
        .s_valid(final_valid), .s_ready(final_ready),
        .s_data({final_plane, final_x, final_y, final_pixels, final_keep, final_frame_last}),
        .m_valid(wr_valid), .m_ready(wr_ready),
        .m_data({wr_plane, wr_x, wr_y, wr_pixels, wr_keep, wr_last})
    );

    // The byte FIFO can pause the entropy coder between macroblocks.
    wire bs_fault;
    bs_out_axis u_bs_out (
        .clk(clk), .rst(rst),
        .out_valid(core_out_valid), .out_data(core_out_data), .done(core_done),
        .m_tready(m_tready), .m_tvalid(m_tvalid), .m_tdata(m_tdata), .m_tlast(m_tlast),
        .entropy_release_hold(entropy_hold), .fault(bs_fault)
    );

    // ---- Rate control feedback ----
    // Count bytes as the core produces them, before output buffering. Gate all picture
    // events with core_cbr so a constant-QP picture contributes no statistics.
    rate_ctrl #(.W_MBS(W_MBS), .H_MBS(H_MBS)) u_rate_ctrl (
        .clk(clk), .rst(rst), .rc_reset(rc_reset_q),
        .pic_start(rc_pic_start), .pic_is_idr(!cur_is_p), .pic_gap(cur_gap),
        .set_mean(cur_mean), .set_p_target(cur_p_target),
        .set_idr_target(cur_idr_target), .set_buf(cur_buf),
        .set_qp_min(cur_qp_min), .set_qp_max(cur_qp_max), .init_qp(base_qp),
        .start_ready(rc_start_ready), .slice_qp(rc_slice_qp),
        .mb_accept(adapter_src_valid && core_cbr), .mb_qp(rc_mb_qp), .mb_qp_valid(rc_mb_qp_valid),
        .stats_valid(enc_stats_valid && core_cbr),
        .stats_mb_idx(enc_stats_mb_idx),
        .stats_bits_header(enc_stats_bits_header),
        .stats_bits_texture(enc_stats_bits_texture),
        .au_byte(core_out_valid && core_cbr), .au_done(core_done && core_cbr),
        .update_done(rc_update_done),
        .st_clear(st_clear),
        .st_f(st_f), .st_f_hwm(st_f_hwm), .st_pic_bytes(st_pic_bytes),
        .st_target(st_target), .st_start_qp(st_start_qp), .st_qp_lo(st_qp_lo),
        .st_qp_hi(st_qp_hi), .st_rows_at_max(st_rows_at_max), .st_guard(st_guard),
        .st_overflow(st_overflow)
    );
`ifndef SYNTHESIS
    // Check that the row QP is valid when the core accepts each macroblock.
    always_ff @(posedge clk) begin
        if (!rst && core_cbr && u_encoder.u_mb_engine.source_accept_c &&
            enc_src_mb_x == '0 && rc_mb_qp_valid !== 1'b1)
            $fatal(1, "enc_system: core accepted the first macroblock of a row without a valid QP");
        if (!rst && adapter_src_valid && core_cbr && !rc_mb_qp_valid)
            $fatal(1, "enc_system: source delivered a macroblock without a valid row QP");
    end
`endif

`ifndef SYNTHESIS
    // Check that the core can accept each start pulse.
    always_ff @(posedge clk)
        if (!rst && enc_frame_start && int'(u_encoder.state_q) != 0)  // S_IDLE
            $fatal(1, "enc_system: frame_start while the core is not idle (start lost)");
`endif

    // ---- Shared reference memory ----
    // Client 0 writes the reconstruction while client 1 reads the other bank for motion search.
    wire [1:0] c_cmd_valid, c_cmd_ready, c_cmd_we, c_wdata_valid, c_wdata_ready;
    wire [1:0] c_wlast, c_wresp_valid, c_rdata_valid, c_rdata_ready, c_rlast;
    wire [1:0][27:0]  c_cmd_addr;
    wire [1:0][7:0]   c_cmd_len;
    wire [1:0][127:0] c_wdata, c_rdata;
    wire [1:0][15:0]  c_wstrb;
    wire [27:0] ref_base;
    wire writer_fault, cache_fault;

    recon_writer #(.W(W), .H(H), .PIC0_BASE(PIC0_BASE), .PIC1_BASE(PIC1_BASE)) u_writer (
        .clk(clk), .rst(rst), .frame_start(src_frame_start),
        .final_valid(wr_valid), .final_ready(wr_ready),
        .final_plane(wr_plane), .final_x(wr_x), .final_y(wr_y),
        .final_pixels(wr_pixels), .final_keep(wr_keep),
        .final_frame_last(wr_last),
        .commit_pulse(commit_pulse), .ref_base(ref_base),
        .reference_valid(writer_ref_valid), .commit_count(commit_count),
        .fault(writer_fault),
        .m_cmd_valid(c_cmd_valid[0]), .m_cmd_ready(c_cmd_ready[0]), .m_cmd_we(c_cmd_we[0]),
        .m_cmd_addr(c_cmd_addr[0]), .m_cmd_len(c_cmd_len[0]),
        .m_wdata_valid(c_wdata_valid[0]), .m_wdata_ready(c_wdata_ready[0]),
        .m_wdata(c_wdata[0]), .m_wstrb(c_wstrb[0]), .m_wlast(c_wlast[0]),
        .m_wresp_valid(c_wresp_valid[0]),
        .m_rdata_ready(c_rdata_ready[0])
    );

    // A commit redirects refill to the completed bank. The search reads one beat per request.
    ref_window_cache #(.W_MBS(W_MBS), .H_MBS(H_MBS)) u_cache (
        .clk(clk), .rst(rst), .commit_pulse(commit_pulse), .ref_base(ref_base),
        .ref_row_release(ref_row_release),
        .pred_rd_valid(ref_rd_valid), .pred_rd_addr(ref_rd_addr),
        .pred_rd_data_valid(ref_rd_data_valid),
        .pred_rd_beat(ref_rd_beat),
        .ref_rows_ready(ref_rows_ready), .fault(cache_fault),
        .m_cmd_valid(c_cmd_valid[1]), .m_cmd_ready(c_cmd_ready[1]), .m_cmd_we(c_cmd_we[1]),
        .m_cmd_addr(c_cmd_addr[1]), .m_cmd_len(c_cmd_len[1]),
        .m_wdata_valid(c_wdata_valid[1]),
        .m_wdata(c_wdata[1]), .m_wstrb(c_wstrb[1]), .m_wlast(c_wlast[1]),
        .m_rdata_valid(c_rdata_valid[1]), .m_rdata_ready(c_rdata_ready[1]),
        .m_rdata(c_rdata[1]), .m_rlast(c_rlast[1])
    );

    mem_burst_arbiter #(.N_CLIENTS(2)) u_arb (
        .clk(clk), .rst(rst),
        .c_cmd_valid(c_cmd_valid), .c_cmd_ready(c_cmd_ready), .c_cmd_we(c_cmd_we),
        .c_cmd_addr(c_cmd_addr), .c_cmd_len(c_cmd_len),
        .c_wdata_valid(c_wdata_valid), .c_wdata_ready(c_wdata_ready),
        .c_wdata(c_wdata), .c_wstrb(c_wstrb), .c_wlast(c_wlast),
        .c_wresp_valid(c_wresp_valid),
        .c_rdata_valid(c_rdata_valid), .c_rdata_ready(c_rdata_ready),
        .c_rdata(c_rdata), .c_rlast(c_rlast),
        .m_cmd_valid(mem_cmd_valid), .m_cmd_ready(mem_cmd_ready), .m_cmd_we(mem_cmd_we),
        .m_cmd_addr(mem_cmd_addr), .m_cmd_len(mem_cmd_len),
        .m_wdata_valid(mem_wdata_valid), .m_wdata_ready(mem_wdata_ready),
        .m_wdata(mem_wdata), .m_wstrb(mem_wstrb), .m_wlast(mem_wlast),
        .m_wresp_valid(mem_wresp_valid),
        .m_rdata_valid(mem_rdata_valid), .m_rdata_ready(mem_rdata_ready),
        .m_rdata(mem_rdata), .m_rlast(mem_rlast)
    );

    // ---- Timing counters ----
    // Queue two input timestamps because the next picture can arrive before commit.
    // Report the low 24 bits of input-to-commit time one clock after commit. The interval
    // from commit to the next core start saturates and is valid one clock after that start.
    // From 2^32 clocks on it can be too small, because the time counter wraps.
    // Track the largest 16-bit gap between successive grants within pictures since reset.
    logic [31:0] now;
    logic [31:0] sof_ts [2];
    logic        sof_wr, sof_rd;
    logic [1:0]  sof_n;
    logic [31:0] last_mb_ts;
    logic        mb_seen;
    logic [31:0] commit_ts;
    logic        commit_seen;
    wire         sof_accept = s_tvalid && s_tready && s_tuser;

    assign picture_done = commit_pulse;
    always_ff @(posedge clk) begin
        if (rst) begin
            now <= '0; sof_wr <= 1'b0; sof_rd <= 1'b0; sof_n <= '0;
            picture_cycles <= '0; picture_cycles_valid <= 1'b0;
            max_mb_cycles <= '0; last_mb_ts <= '0; mb_seen <= 1'b0;
            commit_ts <= '0; commit_seen <= 1'b0;
            boundary_cycles <= '0; boundary_cycles_valid <= 1'b0;
        end else begin
            now <= now + 1'b1;
            picture_cycles_valid <= 1'b0;
            boundary_cycles_valid <= 1'b0;
            if (commit_pulse) begin
                commit_ts <= now; commit_seen <= 1'b1;
            end
            if (enc_frame_start && commit_seen) begin
                boundary_cycles <= (now - commit_ts > 32'hFF_FFFF) ? 24'hFF_FFFF
                                                                   : 24'(now - commit_ts);
                boundary_cycles_valid <= 1'b1;
            end
            if (sof_accept) begin
                sof_ts[sof_wr] <= now;
                sof_wr <= ~sof_wr;
            end
            if (commit_pulse && sof_n != 0) begin
                picture_cycles <= 24'(now - sof_ts[sof_rd]);
                picture_cycles_valid <= 1'b1;
                sof_rd <= ~sof_rd;
            end
            sof_n <= sof_n + 2'(sof_accept) - 2'(commit_pulse && sof_n != 0);
            if (enc_frame_start) mb_seen <= 1'b0;
            if (adapter_src_valid) begin
                if (mb_seen && 16'(now - last_mb_ts) > max_mb_cycles)
                    max_mb_cycles <= 16'(now - last_mb_ts);
                last_mb_ts <= now;
                mb_seen <= 1'b1;
            end
        end
    end

    assign fault_vec = {1'b0, deblock_fault, ownership_fault,
                        source_order_fault | adapter_fault, bs_fault,
                        writer_fault, cache_fault, strip_fault};
endmodule
`default_nettype wire
