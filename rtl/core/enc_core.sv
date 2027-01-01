// Copyright 2026 Mark Gajevskis
// SPDX-License-Identifier: Apache-2.0

// enc_core turns a picture of source macroblocks into an Annex B byte stream and a filtered picture.
//
// Pulse frame_start while idle with the picture controls stable. The next clock resets the
// datapath. An IDR picture starts with the sequence and picture parameter sets (SPS and PPS).
// A P picture repeats them at cycle_start, with a recovery point for cycles of up to 16
// pictures. Only the first slice header starts the engine. Later headers hold off the coder
// while the engine continues. Row flags travel with each macroblock from search to handoff.
// Set src_flags.slice_start at least one clock before the grant of the row's first macroblock.
//
// Each picture with a PPS sets the chroma QP offset, limited to -12..12 and to at least 4 - qp, so that QPc is at
// least 4. With a negative offset keep requested_qp at 4 - offset or above too, at any qp.
// Hold it through all following pictures without a PPS.
// frame_drop enables removal of sparse unit levels in inter luma before reconstruction.
// For each raster position, supply the slot numbers, QP and coding data on src_req && src_valid.
// Both read ports return four samples one clock after the address, first sample in bits 7:0.
// Hold each slot until its release pulse. The engine can reconstruct the next macroblock while
// the entropy coder reads the preceding one. Either deblocking or coding can delay progress.
//
// Take every byte marked out_valid. Only the reconstruction output supports backpressure.
// Each NAL unit has a four-byte start code, a one-byte header and a payload with emulation
// prevention. Allow eight drain clocks after each flush. The one-clock done pulse follows
// both the last drain and deblocking completion. The core is idle in the following clock.

`default_nettype none

module enc_core #(
    parameter int W_MBS = 80,
    parameter int H_MBS = 45,
    parameter int CROP_BOTTOM = 0,
    localparam int N_MBS = W_MBS * H_MBS,
    localparam int MB_X_W = ($clog2(W_MBS) > 1) ? $clog2(W_MBS) : 1,
    localparam int MB_Y_W = ($clog2(H_MBS) > 1) ? $clog2(H_MBS) : 1,
    localparam int MB_IDX_W = ($clog2(N_MBS) > 1) ? $clog2(N_MBS) : 1,
    localparam int X_W = ($clog2(16 * W_MBS) > 1) ?
                         $clog2(16 * W_MBS) : 1,
    localparam int Y_W = ($clog2(16 * H_MBS) > 1) ?
                         $clog2(16 * H_MBS) : 1
) (
    // Motion predictor for the next source position, returned one clock after the query.
    input wire [MB_X_W-1:0] mv_query_mb_x,
    input wire mv_query_has_top,
    // The left neighbour counts with its searched vector, in quarter samples.
    input wire signed [7:0] mv_query_left_mv_x,
    input wire signed [5:0] mv_query_left_mv_y,
    output logic signed [15:0] mv_query_mvp_x, mv_query_mvp_y,

    // Synchronous reset and picture controls. IDR pictures use frame number zero.
    input  wire                    clk,
    input  wire                    rst,
    input  wire                    frame_start,
    input  wire                    frame_is_p,
    input  wire                    frame_drop,
    input  wire signed [4:0]       frame_chroma_qp_offset,
    input  wire                    cycle_start,
    input  wire [4:0]              recovery_count,
    input  wire [3:0]              frame_num,
    input  wire [5:0]              qp,
    // qp sets the PPS initial QP. Its sum with slice_qp_delta must be in 0..51.
    // requested_qp, 0..51, is sampled separately with each macroblock. Below 10 a level
    // can be too large for its CAVLC code.
    input  wire signed [6:0]       slice_qp_delta,
    input  wire [5:0]              requested_qp,
    input  wire [3:0]              idr_pic_id,

    // The engine holds the requested position until the source responds.
    output logic                   src_req,
    output logic [MB_X_W-1:0]      src_mb_x,
    output logic [MB_Y_W-1:0]      src_mb_y,
    output logic [MB_IDX_W-1:0]    src_mb_idx,
    input  wire                    src_valid,
    input wire [1:0] src_slot,
    output wire [8:0] src_rd_addr,
    input wire [31:0] src_rd_data,
    output wire src_release,
    output wire [1:0] src_release_slot,
    // Source and inter predictor slots can be released in different clocks.
    output wire pred_release,
    output wire pred_release_slot,
    input  wire                   src_pred_slot,
    output wire [7:0]             pred_rd_addr,
    input  wire [31:0]            pred_rd_data,
    // Position of the row in its slice and in the refreshed band.
    input  slice_rows_pkg::row_flags_t src_flags,
    // High with a candidate for P16x16, low for an intra macroblock. The vector is in quarter
    // samples, within +/-67 horizontally and +/-19 vertically. In a P picture every macroblock
    // comes with a predictor slot, also one without a candidate, and returns it.
    input  wire                    src_candidate,
    input  wire signed [15:0]      src_mv_l0_x_qpel,
    input  wire signed [15:0]      src_mv_l0_y_qpel,
    // Candidates supply the search SAD. p_decided pulses once when the engine stores the
    // decision in its motion context.
    input  wire [16:0]             src_p16_y_sad,
    output wire                    p_decided,

    // Hold the completed coder's level bank to delay the next handoff and slice completion.
    input  wire                    entropy_release_hold,

    // Byte output, picture completion and the level bank access error flag.
    output logic                   out_valid,
    output logic [7:0]             out_data,
    output logic                   done,
    output logic                   ownership_violation_q,

    // Transfer filtered samples on valid and ready together. Place them by plane and
    // coordinates and write only the lanes selected by keep.
    output wire                    final_recon_valid,
    input  wire                    final_recon_ready,
    output wire [1:0]              final_recon_plane,
    output wire [X_W-1:0]          final_recon_x,
    output wire [Y_W-1:0]          final_recon_y,
    output wire [31:0]             final_recon_pixels,
    output wire [3:0]              final_recon_keep,
    output wire                    final_recon_frame_last,
    output wire                    deblock_fault,

    // One pulse per macroblock with its header and residual bits, before emulation prevention.
    // The header bits exclude mb_skip_run, so both counts are zero for a skip.
    output logic                   stats_valid,
    output logic [MB_IDX_W-1:0]    stats_mb_idx,
    output logic [15:0]            stats_bits_header,
    output logic [15:0]            stats_bits_texture
);

    // ---- Picture control ----
    // Each unit proceeds from start code and header to payload, flush and drain.
    typedef enum logic [4:0] {
        S_IDLE, S_FRAME_RESET,
        S_SPS_SC, S_SPS_HEADER, S_SPS_KICK, S_SPS_BODY,
        S_SPS_FLUSH, S_SPS_DRAIN,
        S_PPS_SC, S_PPS_HEADER, S_PPS_KICK, S_PPS_BODY, S_PPS_WAIT,
        S_PPS_FLUSH, S_PPS_DRAIN,
        S_SEI_SC, S_SEI_BODY,
        S_SLICE_SC, S_SLICE_HEADER, S_SH_KICK, S_SH_BODY, S_SLICE_BODY,
        S_SLICE_STOP, S_SLICE_FLUSH, S_SLICE_DRAIN,
        S_DEBLOCK_WAIT, S_DONE
    } state_t;

    state_t state_q, state_d;
    logic [1:0] sc_idx_q;
    logic [3:0] drain_q;
    // qp is in 10..51. For 10..15 the lower bound is 4 - qp.
    wire signed [4:0] offset_min = qp < 6'd16 ? 5'sd4 - $signed({1'b0, qp[3:0]}) : -5'sd12;
    wire signed [4:0] limited_offset = frame_chroma_qp_offset < offset_min ? offset_min :
                                      frame_chroma_qp_offset > 5'sd12 ? 5'sd12 : frame_chroma_qp_offset;
    logic signed [4:0] chroma_qp_offset_q;
    logic [5:0] qp_q;
    logic [5:0] slice_qp_q;
    logic signed [6:0] slice_qp_delta_q;
    wire signed [7:0] slice_qp_sum_c = $signed({2'b00, qp}) +
                                       $signed({slice_qp_delta[6], slice_qp_delta});
    logic [3:0] idr_pic_id_q;
    logic frame_is_p_q, frame_drop_q, cycle_start_q;
    logic [4:0] recovery_count_q;
    logic [MB_IDX_W-1:0] first_mb_q;
    logic slice_unfiltered_q;
    logic entropy_slice_last_q;
    slice_rows_pkg::row_flags_t engine_flags;
    logic [3:0] frame_num_q;
    wire sub_rst = rst || (state_q == S_FRAME_RESET);

    // ---- Macroblock engine and entropy coder ----
    // Source coordinates belong to the front. The coder takes the tail's position and modes
    // on engine_handoff and reads levels from the bank selected for that macroblock.
    logic engine_frame_start;
    logic engine_handoff, engine_handoff_ready;
    logic [MB_IDX_W-1:0] engine_mb_idx;
    logic [1:0] engine_i16_mode, engine_chroma_mode;
    logic engine_cbp_luma_ac;
    logic [1:0] engine_cbp_chroma;
    logic [27*5-1:0] engine_tc;
    logic [8:0] qlevel_b_index;
    logic signed [15:0] qlevel_b_rdata;
    logic engine_ownership_violation;
    logic engine_src_req;
    logic [MB_X_W-1:0] engine_src_mb_x;
    logic [MB_Y_W-1:0] engine_src_mb_y;
    logic [MB_IDX_W-1:0] engine_src_mb_idx;

    logic pending_q;
    logic entropy_completed_q;
    logic entropy_release;
    logic entropy_done;
    logic entropy_wr_valid;
    logic [3:0] entropy_wr_n;
    logic [7:0] entropy_wr_data;
    logic [15:0] entropy_header_bits;
    logic [15:0] entropy_texture_bits;
    logic [MB_X_W-1:0] handoff_mb_x;
    logic [MB_Y_W-1:0] handoff_mb_y;

    logic engine_mb_is_inxn;
    logic engine_mb_is_skip;
    logic engine_mb_is_p16;
    logic signed [15:0] engine_mvd_l0_x;
    logic signed [15:0] engine_mvd_l0_y;
    logic [16*4-1:0] engine_inxn_chosen_spec;
    logic [16*4-1:0] engine_inxn_pred_spec;
    logic [3:0] engine_cbp_luma_4bits;
    logic signed [6:0] engine_mb_qp_delta;
    logic [8*5-1:0] engine_top_tc_snapshot;

    // Unfiltered rows go directly to deblocking. The completion pulse qualifies their metadata.
    logic engine_recon_valid;
    wire engine_recon_ready;
    logic [31:0] engine_recon_pixels;
    logic [4:0] engine_recon_tag;
    logic [1:0] engine_recon_row;
    logic engine_recon_mb_done;
    logic [MB_X_W-1:0] engine_recon_mb_x;
    logic [MB_Y_W-1:0] engine_recon_mb_y;
    logic [5:0] engine_recon_effective_qpy;
    logic engine_recon_inter;
    logic signed [15:0] engine_recon_mv_l0_x;
    logic signed [15:0] engine_recon_mv_l0_y;
    logic [15:0] engine_recon_luma_nz_4x4;

    // The filter can signal space in advance of a slot release. This gates adoption in the
    // tail. I4x4 also requires immediate readiness.
    wire deblock_mb_admit;
    assign src_req = engine_src_req;
    assign src_mb_x = engine_src_mb_x;
    assign src_mb_y = engine_src_mb_y;
    assign src_mb_idx = engine_src_mb_idx;

    // The level bank checks for an outstanding handoff before processing a release.
    // Let the engine switch banks only from the clock after release.
    assign engine_handoff_ready = !pending_q && state_q == S_SLICE_BODY;
    assign entropy_release = entropy_completed_q && !entropy_release_hold;
    assign ownership_violation_q = engine_ownership_violation;

    mb_engine #(.W_MBS(W_MBS), .H_MBS(H_MBS)) u_mb_engine (
        .clk(clk), .rst(sub_rst), .frame_start(engine_frame_start),
        .frame_is_p(frame_is_p_q), .frame_drop(frame_drop_q),
        .chroma_qp_offset(chroma_qp_offset_q),
        .frame_qp(slice_qp_q),
        .requested_qp(requested_qp),
        .src_req(engine_src_req),
        .src_mb_x(engine_src_mb_x), .src_mb_y(engine_src_mb_y),
        .src_mb_idx(engine_src_mb_idx),
        .src_valid(src_valid),
        .src_slot(src_slot), .src_rd_addr(src_rd_addr), .src_rd_data(src_rd_data),
        .src_release(src_release), .src_release_slot(src_release_slot),
        .pred_release(pred_release), .pred_release_slot(pred_release_slot),
        .src_pred_slot(src_pred_slot),
        .pred_rd_addr(pred_rd_addr), .pred_rd_data(pred_rd_data),
        .src_flags(src_flags), .mb_flags(engine_flags),
        .src_candidate(src_candidate),
        .recon_admit_hold(!deblock_mb_admit),
        .mv_query_mb_x(mv_query_mb_x), .mv_query_has_top(mv_query_has_top),
        .mv_query_left_mv_x(mv_query_left_mv_x), .mv_query_left_mv_y(mv_query_left_mv_y),
        .mv_query_mvp_x(mv_query_mvp_x), .mv_query_mvp_y(mv_query_mvp_y),
        .src_mv_l0_x_qpel(src_mv_l0_x_qpel),
        .src_mv_l0_y_qpel(src_mv_l0_y_qpel),
        .src_p16_y_sad(src_p16_y_sad),
        .p_decided(p_decided),
        .mb_idx(engine_mb_idx),
        .mb_x(handoff_mb_x), .mb_y(handoff_mb_y),
        .i16_mode_q(engine_i16_mode), .chroma_mode_q(engine_chroma_mode),
        .handoff(engine_handoff), .handoff_ready(engine_handoff_ready),
        .qlevel_release(entropy_release),
        .qlevel_b_index(qlevel_b_index), .qlevel_b_rdata(qlevel_b_rdata),
        .qlevel_ownership_violation_q(engine_ownership_violation),
        .cbp_luma_ac(engine_cbp_luma_ac), .cbp_chroma(engine_cbp_chroma),
        .tc_per_block(engine_tc),
        .mb_is_inxn(engine_mb_is_inxn),
        .mb_is_skip(engine_mb_is_skip),
        .mb_is_p16(engine_mb_is_p16),
        .mvd_l0_x(engine_mvd_l0_x),
        .mvd_l0_y(engine_mvd_l0_y),
        .inxn_chosen_spec(engine_inxn_chosen_spec),
        .inxn_pred_spec(engine_inxn_pred_spec),
        .cbp_luma_4bits(engine_cbp_luma_4bits),
        .mb_qp_delta(engine_mb_qp_delta),
        .top_tc_snapshot(engine_top_tc_snapshot),
        .recon_valid(engine_recon_valid),
        .recon_ready(engine_recon_ready),
        .recon_pixels(engine_recon_pixels),
        .recon_tag(engine_recon_tag),
        .recon_row(engine_recon_row),
        .recon_mb_done(engine_recon_mb_done),
        .recon_mb_x(engine_recon_mb_x),
        .recon_mb_y(engine_recon_mb_y),
        .recon_effective_qpy(engine_recon_effective_qpy),
        .recon_inter(engine_recon_inter),
        .recon_mv_l0_x(engine_recon_mv_l0_x),
        .recon_mv_l0_y(engine_recon_mv_l0_y),
        .recon_luma_nz_4x4(engine_recon_luma_nz_4x4)
    );

    // ---- Deblocking ----
    // Remember completion even if the last filtered samples leave before the last coded byte.
    wire deblock_frame_done_i;

    deblock_engine #(.W_MBS(W_MBS), .H_MBS(H_MBS)) u_deblock (
        .chroma_qp_offset(chroma_qp_offset_q),
        .clk(clk), .rst(sub_rst), .frame_start(engine_frame_start),
        .recon_valid(engine_recon_valid),
        .recon_ready(engine_recon_ready),
        .recon_pixels(engine_recon_pixels),
        .recon_tag(engine_recon_tag), .recon_row(engine_recon_row),
        .recon_mb_done(engine_recon_mb_done),
        .recon_mb_x(engine_recon_mb_x),
        .recon_mb_y(engine_recon_mb_y),
        .recon_effective_qpy(engine_recon_effective_qpy),
        .recon_inter(engine_recon_inter),
        .recon_unfiltered_top(engine_flags.unfiltered_top),
        .recon_mv_l0_x(engine_recon_mv_l0_x),
        .recon_mv_l0_y(engine_recon_mv_l0_y),
        .recon_luma_nz_4x4(engine_recon_luma_nz_4x4),
        .final_valid(final_recon_valid),
        .final_ready(final_recon_ready),
        .final_plane(final_recon_plane),
        .final_x(final_recon_x), .final_y(final_recon_y),
        .final_pixels(final_recon_pixels),
        .final_keep(final_recon_keep),
        .final_frame_last(final_recon_frame_last),
        .frame_done(deblock_frame_done_i),
        .mb_admit_ready(deblock_mb_admit),
        .fault(deblock_fault)
    );

    logic deblock_done_seen_q;
    wire deblock_complete = deblock_done_seen_q ||
                            deblock_frame_done_i;
    always_ff @(posedge clk) begin
        if (sub_rst)
            deblock_done_seen_q <= 1'b0;
        else if (deblock_frame_done_i)
            deblock_done_seen_q <= 1'b1;
    end

    // ---- Entropy coding ----
    // A handoff starts one macroblock. The packetizer can stall the coder's output.
    logic [MB_IDX_W-1:0] entropy_mb_idx_q;

    wire slice_last = engine_flags.slice_end && handoff_mb_x == MB_X_W'(W_MBS - 1);
    wire picture_last = entropy_mb_idx_q == MB_IDX_W'(N_MBS - 1);
    logic epb_in_ready;
    mb_entropy_coder #(.W_MBS(W_MBS), .H_MBS(H_MBS)) u_entropy (
        .clk(clk), .rst(sub_rst), .frame_start(engine_frame_start),
        .frame_is_p(frame_is_p_q),
        .start(engine_handoff),
        .mb_is_skip(engine_mb_is_skip),
        .mb_is_p16(engine_mb_is_p16),
        .mvd_l0_x(engine_mvd_l0_x),
        .mvd_l0_y(engine_mvd_l0_y),
        .slice_last(slice_last), .slice_first_row(engine_flags.slice_start),
        .mb_x(handoff_mb_x),
        .i16_mode(engine_i16_mode), .chroma_mode(engine_chroma_mode),
        .cbp_luma_ac(engine_cbp_luma_ac), .cbp_chroma(engine_cbp_chroma),
        .mb_is_inxn(engine_mb_is_inxn),
        .inxn_chosen_spec(engine_inxn_chosen_spec),
        .inxn_pred_spec(engine_inxn_pred_spec),
        .cbp_luma_4bits(engine_cbp_luma_4bits),
        .mb_qp_delta(engine_mb_qp_delta),
        .top_tc_snapshot(engine_top_tc_snapshot),
        .tc_per_block(engine_tc), .mb_done(entropy_done),
        .qlevel_b_index(qlevel_b_index), .qlevel_b_rdata(qlevel_b_rdata),
        .wr_stall(!epb_in_ready), .wr_valid(entropy_wr_valid),
        .wr_n(entropy_wr_n), .wr_data(entropy_wr_data),
        .metric_header_bits(entropy_header_bits),
        .metric_texture_bits(entropy_texture_bits)
    );

    // Remember completion until release is allowed. The index also identifies the last
    // macroblock when the slice controller checks for release.
    always_ff @(posedge clk) begin
        if (sub_rst) begin
            pending_q <= 1'b0;
            entropy_completed_q <= 1'b0;
            entropy_mb_idx_q <= '0;
            entropy_slice_last_q <= 1'b0;
        end else begin
            if (engine_handoff) begin
                pending_q <= 1'b1;
                entropy_mb_idx_q <= engine_mb_idx;
                entropy_slice_last_q <= slice_last;
            end
            if (entropy_done)
                entropy_completed_q <= 1'b1;
            if (entropy_release) begin
                pending_q <= 1'b0;
                entropy_completed_q <= 1'b0;
            end
        end
    end

    // ---- Parameter sets and slice header ----
    // The two ROMs supply complete bytes including trailing bits. The slice header can
    // end partway through a byte, immediately followed by macroblock data.
    logic sps_start, sps_done, sps_wr_valid;
    logic [7:0] sps_wr_data;
    logic pps_start, pps_done, pps_wr_valid;
    logic [7:0] pps_wr_data;
    logic sh_start, sh_done, sh_wr_valid;
    logic [3:0] sh_wr_n;
    logic [7:0] sh_wr_data;

    sps_rom #(.W_MBS(W_MBS), .H_MBS(H_MBS), .CROP_BOTTOM(CROP_BOTTOM)) u_sps (
        .clk(clk), .rst(sub_rst), .start(sps_start),
        .done(sps_done), .wr_valid(sps_wr_valid),
        .wr_data(sps_wr_data));
    pps_rom u_pps (.clk(clk), .rst(sub_rst), .start(pps_start),
        .qp(qp_q), .chroma_qp_offset(chroma_qp_offset_q), .done(pps_done),
        .wr_valid(pps_wr_valid), .wr_data(pps_wr_data));
    slice_header_writer #(.ADDR_W(MB_IDX_W)) u_sh (.clk(clk), .rst(sub_rst), .start(sh_start),
        .frame_is_p(frame_is_p_q), .frame_num(frame_num_q),
        .first_mb_in_slice(first_mb_q), .unfiltered_top(slice_unfiltered_q),
        .idr_pic_id(idr_pic_id_q), .slice_qp_delta(slice_qp_delta_q),
        .done(sh_done),
        .wr_valid(sh_wr_valid), .wr_n(sh_wr_n), .wr_data(sh_wr_data));

    // ---- Payload packing and emulation prevention ----
    // The parameter sets and slices share one bit writer. Only payload bytes pass through the packetizer.
    logic bw_wr_valid;
    logic [3:0] bw_wr_n;
    logic [7:0] bw_wr_data;
    logic bw_flush, bw_byte_valid;
    logic [7:0] bw_byte_data;
    logic epb_flush, epb_out_valid;
    logic [7:0] epb_out_data;

    bit_writer u_bw (.clk(clk), .rst(sub_rst), .wr_valid(bw_wr_valid),
        .wr_n(bw_wr_n), .wr_data(bw_wr_data), .flush(bw_flush),
        .byte_valid(bw_byte_valid),
        .byte_data(bw_byte_data) );
    nal_packetizer u_epb (.clk(clk), .rst(sub_rst),
        .in_valid(bw_byte_valid), .in_data(bw_byte_data),
        .in_ready(epb_in_ready), .flush(epb_flush),
        .out_valid(epb_out_valid), .out_data(epb_out_data));

    always_comb begin
        bw_wr_valid = 1'b0;
        bw_wr_n = 4'd0;
        bw_wr_data = 8'd0;
        unique case (state_q)
            S_SPS_BODY: begin
                bw_wr_valid = sps_wr_valid; bw_wr_n = 4'd8; bw_wr_data = sps_wr_data;
            end
            S_PPS_BODY: begin
                bw_wr_valid = pps_wr_valid; bw_wr_n = 4'd8; bw_wr_data = pps_wr_data;
            end
            S_SH_BODY: begin
                bw_wr_valid = sh_wr_valid; bw_wr_n = sh_wr_n; bw_wr_data = sh_wr_data;
            end
            S_SLICE_BODY: begin
                // The coder holds its output during a stall. Write the held bits only once.
                bw_wr_valid = entropy_wr_valid && epb_in_ready;
                bw_wr_n = entropy_wr_n;
                bw_wr_data = entropy_wr_data;
            end
            // The parameter sets already include a stop bit. Only the slice needs one here.
            S_SLICE_STOP: begin
                bw_wr_valid = 1'b1; bw_wr_n = 4'd1; bw_wr_data = 8'h01;
            end
            default: ;
        endcase
    end

    // Flush the partial byte first. Clear the packetizer's zero count at the end of the drain.
    assign bw_flush = (state_q == S_SPS_FLUSH) ||
                      (state_q == S_PPS_FLUSH) ||
                      (state_q == S_SLICE_FLUSH);
    assign epb_flush = ((state_q == S_SPS_DRAIN) && (drain_q == 4'd7)) ||
                       ((state_q == S_PPS_DRAIN) && (drain_q == 4'd7)) ||
                       ((state_q == S_SLICE_DRAIN) && (drain_q == 4'd7));

    assign sps_start = (state_q == S_SPS_KICK);
    assign pps_start = (state_q == S_PPS_KICK);
    assign sh_start = (state_q == S_SH_KICK);
    assign engine_frame_start = (state_q == S_SH_BODY) && sh_done && first_mb_q == 0;

    // Recovery point payload: ue(count), exact_match_flag, three zeros and alignment.
    // The NAL header and payload type are both 06. No pair of zero bytes can occur.
    function automatic logic [15:0] recovery_payload(input logic [3:0] count);
        logic [4:0] code;
        code = {1'b0, count} + 5'd1;
        if (count == 0) return 16'hc400;
        if (count <= 2) return {1'b0, code[1:0], 5'b10001, 8'd0};
        if (count <= 6) return {2'b0, code[2:0], 5'b10001, 6'd0};
        if (count <= 14) return {3'b0, code[3:0], 5'b10001, 4'd0};
        return 16'h0844;
    endfunction
    wire [15:0] sei_payload = recovery_payload(recovery_count_q[3:0]);
    wire sei_short = recovery_count_q < 3;
    wire sei_last = drain_q == (sei_short ? 4'd4 : 4'd5);

    // ---- Annex B byte stream ----
    // Send 00 00 00 01 followed by the NAL header directly, then select the escaped payload.
    always_comb begin
        out_valid = 1'b0;
        out_data = 8'd0;
        unique case (state_q)
            S_SPS_SC, S_PPS_SC, S_SEI_SC, S_SLICE_SC: begin
                out_valid = 1'b1;
                out_data = (sc_idx_q == 2'd3) ? 8'h01 : 8'h00;
            end
            S_SPS_HEADER: begin out_valid = 1'b1; out_data = 8'h67; end
            S_PPS_HEADER: begin out_valid = 1'b1; out_data = 8'h68; end
            S_SEI_BODY: begin
                out_valid = 1'b1;
                case (drain_q)
                    4'd0, 4'd1: out_data = 8'h06;
                    4'd2: out_data = sei_short ? 8'd1 : 8'd2;
                    4'd3: out_data = sei_payload[15:8];
                    4'd4: out_data = sei_short ? 8'h80 : sei_payload[7:0];
                    default: out_data = 8'h80;
                endcase
            end
            S_SLICE_HEADER: begin
                out_valid = 1'b1;
                out_data = frame_is_p_q ? 8'h41 : 8'h65;
            end
            S_SPS_BODY, S_SPS_FLUSH, S_SPS_DRAIN,
            S_PPS_BODY, S_PPS_WAIT, S_PPS_FLUSH, S_PPS_DRAIN,
            S_SH_KICK, S_SH_BODY, S_SLICE_BODY,
            S_SLICE_STOP, S_SLICE_FLUSH, S_SLICE_DRAIN: begin
                out_valid = epb_out_valid;
                out_data = epb_out_data;
            end
            default: ;
        endcase
    end

    // Finish the slice only after the entropy coder releases the final level bank.
    always_comb begin
        state_d = state_q;
        unique case (state_q)
            S_IDLE:          state_d = frame_start ? S_FRAME_RESET : S_IDLE;
            S_FRAME_RESET:   state_d = frame_is_p_q && !cycle_start_q ? S_SLICE_SC : S_SPS_SC;
            S_SPS_SC:        state_d = (sc_idx_q == 2'd3) ? S_SPS_HEADER : S_SPS_SC;
            S_SPS_HEADER:    state_d = S_SPS_KICK;
            S_SPS_KICK:      state_d = S_SPS_BODY;
            S_SPS_BODY:      state_d = sps_done ? S_SPS_FLUSH : S_SPS_BODY;
            S_SPS_FLUSH:     state_d = S_SPS_DRAIN;
            S_SPS_DRAIN:     state_d = (drain_q == 4'd7) ? S_PPS_SC : S_SPS_DRAIN;
            S_PPS_SC:        state_d = (sc_idx_q == 2'd3) ? S_PPS_HEADER : S_PPS_SC;
            S_PPS_HEADER:    state_d = S_PPS_KICK;
            S_PPS_KICK:      state_d = S_PPS_BODY;
            S_PPS_BODY:      state_d = pps_done ? S_PPS_WAIT : S_PPS_BODY;
            // An idle clock before the flush. The payload already has its stop bit.
            S_PPS_WAIT:      state_d = S_PPS_FLUSH;
            S_PPS_FLUSH:     state_d = S_PPS_DRAIN;
            S_PPS_DRAIN:     state_d = (drain_q == 4'd7) ?
                (cycle_start_q && !recovery_count_q[4] ? S_SEI_SC : S_SLICE_SC) : S_PPS_DRAIN;
            S_SEI_SC:        state_d = (sc_idx_q == 2'd3) ? S_SEI_BODY : S_SEI_SC;
            S_SEI_BODY:      state_d = sei_last ? S_SLICE_SC : S_SEI_BODY;
            S_SLICE_SC:      state_d = (sc_idx_q == 2'd3) ? S_SLICE_HEADER : S_SLICE_SC;
            S_SLICE_HEADER:  state_d = S_SH_KICK;
            S_SH_KICK:       state_d = S_SH_BODY;
            S_SH_BODY:       state_d = sh_done ? S_SLICE_BODY : S_SH_BODY;
            S_SLICE_BODY:    state_d = (entropy_release && entropy_slice_last_q) ? S_SLICE_STOP : S_SLICE_BODY;
            S_SLICE_STOP:    state_d = S_SLICE_FLUSH;
            S_SLICE_FLUSH:   state_d = S_SLICE_DRAIN;
            S_SLICE_DRAIN:   state_d = (drain_q == 4'd7) ?
                (picture_last ? (deblock_complete ? S_DONE : S_DEBLOCK_WAIT) : S_SLICE_SC) : S_SLICE_DRAIN;
            S_DEBLOCK_WAIT:  state_d = deblock_complete ? S_DONE : S_DEBLOCK_WAIT;
            S_DONE:          state_d = S_IDLE;
            default:         state_d = S_IDLE;
        endcase
    end

    always_ff @(posedge clk) begin
        if (rst) begin
            state_q <= S_IDLE;
            sc_idx_q <= 2'd0;
            drain_q <= 4'd0;
            chroma_qp_offset_q <= 5'sd0;
            qp_q <= 6'd28;
            slice_qp_q <= 6'd28;
            slice_qp_delta_q <= 7'sd0;
            idr_pic_id_q <= 4'd0;
            frame_is_p_q <= 1'b0;
            frame_drop_q <= 1'b0;
            frame_num_q <= 4'd0;
            done <= 1'b0;
        end else begin
            state_q <= state_d;
            done <= (state_d == S_DONE);
            if ((state_q == S_IDLE) && frame_start) begin
                cycle_start_q <= cycle_start;
                recovery_count_q <= recovery_count;
                first_mb_q <= '0;
                slice_unfiltered_q <= 1'b0;
                if (!frame_is_p || cycle_start)
                    chroma_qp_offset_q <= limited_offset;
                qp_q <= qp;
                slice_qp_q <= slice_qp_sum_c[5:0];
                slice_qp_delta_q <= slice_qp_delta;
`ifndef SYNTHESIS
                // Check the signed sum before narrowing it to six bits.
                if ((slice_qp_sum_c < 8'sd0) || (slice_qp_sum_c > 8'sd51))
                    $fatal(1, "enc_core: QP %0d plus slice delta %0d is outside 0..51",
                           qp, slice_qp_delta);
`endif
                idr_pic_id_q <= idr_pic_id;
                frame_is_p_q <= frame_is_p;
                frame_drop_q <= frame_drop;
                frame_num_q <= frame_is_p ? frame_num : 4'd0;
            end
            // At handoff the effective QP includes this macroblock's delta, if present.
            // Save it before the tail can adopt a macroblock from the next slice.
            if (engine_handoff && slice_last) begin
                first_mb_q <= engine_mb_idx + 1'b1;
                slice_unfiltered_q <= engine_flags.unfiltered_next;
                slice_qp_delta_q <= $signed({1'b0, engine_recon_effective_qpy}) - $signed({1'b0, qp_q});
            end
            if ((state_q == S_SPS_SC) || (state_q == S_PPS_SC) || (state_q == S_SEI_SC) ||
                (state_q == S_SLICE_SC))
                sc_idx_q <= sc_idx_q + 2'd1;
            else
                sc_idx_q <= 2'd0;
            if ((state_q == S_SPS_DRAIN) || (state_q == S_PPS_DRAIN) ||
                (state_q == S_SLICE_DRAIN) || (state_q == S_SEI_BODY))
                drain_q <= drain_q + 4'd1;
            else
                drain_q <= 4'd0;
        end
    end

`ifndef SYNTHESIS
    // Cross-check the two handoffs by row, even when the front has entered another slice.
    slice_rows_pkg::row_flags_t checked_flags [H_MBS];
    logic header_ready_q;
    logic [MB_IDX_W-1:0] header_first_q;
    always_ff @(posedge clk) begin
        if (sub_rst) begin
            header_ready_q <= 1'b0;
            header_first_q <= '0;
        end else begin
            if (src_valid && src_req) begin
                if (src_mb_x == 0) checked_flags[src_mb_y] <= src_flags;
                else if (checked_flags[src_mb_y] !== src_flags)
                    $fatal(1, "enc_core: row flags changed within row %0d", src_mb_y);
            end
            if (sh_done) begin
                header_ready_q <= 1'b1;
                header_first_q <= first_mb_q;
            end
            if (engine_handoff) begin
                if (engine_flags !== checked_flags[handoff_mb_y])
                    $fatal(1, "enc_core: misplaced flags at row %0d", handoff_mb_y);
                if (!header_ready_q || state_q != S_SLICE_BODY ||
                    ((engine_flags.slice_start && handoff_mb_x == 0) !== (engine_mb_idx == header_first_q)))
                    $fatal(1, "enc_core: missing slice header for macroblock %0d", engine_mb_idx);
                if (slice_last) header_ready_q <= 1'b0;
            end
        end
    end
`endif

    // ---- Rate control statistics ----
    // Register the coder's counts on entropy_done, independently of any delay in bank release.
    logic measure_active_q;
    always_ff @(posedge clk) begin
        if (sub_rst) begin
            measure_active_q <= 1'b0;
            stats_valid <= 1'b0;
            stats_mb_idx <= '0;
            stats_bits_header <= 16'd0;
            stats_bits_texture <= 16'd0;
        end else begin
            stats_valid <= 1'b0;
            if (engine_handoff) begin
                measure_active_q <= 1'b1;
            end else if (measure_active_q) begin
                if (entropy_done) begin
                    measure_active_q <= 1'b0;
                    stats_valid <= 1'b1;
                    stats_mb_idx <= entropy_mb_idx_q;
                    stats_bits_header <= entropy_header_bits;
                    stats_bits_texture <= entropy_texture_bits;
                end
            end
        end
    end
endmodule

`default_nettype wire
