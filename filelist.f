// Copyright 2026 Mark Gajevskis
// SPDX-License-Identifier: Apache-2.0

// Source files of the encoder. The paths are relative to this directory, so call Verilator with
// -f filelist.f from here. syn/build.tcl reads the same list.

// Packages come before their users.
rtl/core/block_mapping_pkg.sv
rtl/core/chroma_qp_pkg.sv
rtl/residual/quant_tables_pkg.sv
rtl/system/mem_burst_pkg.sv
rtl/system/slice_rows_pkg.sv

// Entropy coding: CAVLC and Exp-Golomb codes.
rtl/entropy/bit_chunker.sv
rtl/entropy/bit_writer.sv
rtl/entropy/cavlc_block_gen.sv
rtl/entropy/cavlc_merge64.sv
rtl/entropy/coeff_token_lut.sv
rtl/entropy/expgolomb_se.sv
rtl/entropy/expgolomb_ue.sv
rtl/entropy/mb_entropy_coder.sv
rtl/entropy/run_before_lut.sv
rtl/entropy/total_zeros_lut.sv

// Parameter sets, slice header, macroblock header, NAL units.
rtl/syntax/mb_field_ser.sv
rtl/syntax/nal_packetizer.sv
rtl/syntax/pps_rom.sv
rtl/syntax/slice_header_writer.sv
rtl/syntax/sps_rom.sv

// Intra prediction and its mode decision.
rtl/intra/eval_engine.sv
rtl/intra/eval_lanes.sv
rtl/intra/intra_predictor.sv
rtl/intra/ring_builder.sv

// Transform, quantisation and reconstruction.
rtl/residual/qlevel_bank.sv
rtl/residual/quant_lanes.sv
rtl/residual/resid_stream.sv
rtl/residual/xform_rc.sv

// Motion search and inter prediction.
rtl/inter/inter_pred_store.sv
rtl/inter/mv_context_pipe.sv
rtl/inter/p16_subpel_search.sv
rtl/inter/ref_mb_source_stream.sv
rtl/inter/subpel_chroma.sv
rtl/inter/subpel_cost.sv
rtl/inter/subpel_ctrl.sv
rtl/inter/subpel_fetch.sv
rtl/inter/subpel_filters.sv
rtl/inter/subpel_planes.sv
rtl/inter/subpel_pred_store.sv
rtl/inter/subpel_rotator.sv
rtl/inter/subpel_sad_array.sv
rtl/inter/subpel_sorter.sv
rtl/inter/subpel_src.sv
rtl/inter/subpel_window.sv

// Deblocking filter.
rtl/deblock/deblock_edge_pipe.sv
rtl/deblock/deblock_engine.sv
rtl/deblock/deblock_filter_ctrl.sv
rtl/deblock/deblock_stream.sv

// Macroblock engine and stream assembly.
rtl/core/enc_core.sv
rtl/core/mb_engine.sv
rtl/core/mb_source_stream.sv
rtl/core/row_context.sv

// Input buffer, reference window, memory port, output, rate control.
rtl/system/axi_async_fifo.sv
rtl/system/bs_out_axis.sv
rtl/system/enc_system.sv
rtl/system/mb_row_gate.sv
rtl/system/mem_burst_arbiter.sv
rtl/system/mem_burst_axi4.sv
rtl/system/rate_ctrl.sv
rtl/system/rate_ctrl_segram.sv
rtl/system/recon_writer.sv
rtl/system/ref_window_cache.sv
rtl/system/reg_slice2.sv
rtl/system/ring_ram.sv
rtl/system/slice_rows.sv
rtl/system/vid_in_strip_buffer.sv

// Top level modules.
rtl/top/h264_enc_720p.sv
rtl/top/h264_enc_720p_axi4.sv
