# Copyright 2026 Mark Gajevskis
# SPDX-License-Identifier: Apache-2.0

"""Baseline parameter sets and recovery points (H.264 clauses 7.3.2, A and D)."""

from operator import index

from .bitstream import BitWriter, nal

# Level and maximum frame size in macroblocks, starting at level 1.1.
_LEVELS = (
    (11, 396),
    (21, 792),
    (22, 1620),
    (31, 3600),
    (32, 5120),
    (40, 8192),
    (42, 8704),
    (50, 22080),
    (51, 36864),
)


def sps(width_mbs: int, height_mbs: int, crop_bottom: int = 0) -> bytes:
    """Select the level by area and dimensions and signal one reference with POC type 2.

    A decoder cuts crop_bottom luma lines, an even number, off the bottom before display.
    """
    w, h, crop_bottom = index(width_mbs), index(height_mbs), index(crop_bottom)
    levels = (
        level for level, limit in _LEVELS if w * h <= limit and w * w <= 8 * limit and h * h <= 8 * limit
    )
    level = next(levels, None)
    if level is None:
        raise ValueError("picture size exceeds the limits of Level 5.1")
    if crop_bottom not in range(0, 16, 2):
        raise ValueError(f"crop_bottom must be even and 0 to 14, not {crop_bottom}")
    bw = BitWriter()
    bw.write_bits(8, 66)  # profile_idc: Baseline
    bw.write_bits(8, 0xC0)  # constraint_set0_flag and constraint_set1_flag: Constrained Baseline
    bw.write_bits(8, level)  # level_idc
    bw.ue(0)  # seq_parameter_set_id
    bw.ue(0)  # log2_max_frame_num_minus4: frame_num has four bits
    bw.ue(2)  # pic_order_cnt_type: output order is decoding order
    bw.ue(1)  # max_num_ref_frames
    bw.write_bits(1, 0)  # gaps_in_frame_num_value_allowed_flag
    bw.ue(w - 1)  # pic_width_in_mbs_minus1
    bw.ue(h - 1)  # pic_height_in_map_units_minus1
    bw.write_bits(2, 0b11)  # frame_mbs_only_flag and direct_8x8_inference_flag
    bw.write_bits(1, crop_bottom != 0)  # frame_cropping_flag
    if crop_bottom:
        for offset in (0, 0, 0, crop_bottom // 2):  # left, right, top, bottom in steps of two samples
            bw.ue(offset)
    bw.write_bits(1, 0)  # vui_parameters_present_flag
    return nal(7, 3, bw.finish())


def pps(qp: int, chroma_qp_offset: int = 0) -> bytes:
    """Signal CAVLC, one slice group and explicit deblocking control."""
    bw = BitWriter()
    bw.ue(0)  # pic_parameter_set_id
    bw.ue(0)  # seq_parameter_set_id
    bw.write_bits(2, 0)  # entropy_coding_mode_flag: CAVLC, bottom_field_pic_order_in_frame_present_flag
    bw.ue(0)  # num_slice_groups_minus1
    bw.ue(0)  # num_ref_idx_l0_default_active_minus1
    bw.ue(0)  # num_ref_idx_l1_default_active_minus1
    bw.write_bits(3, 0)  # weighted_pred_flag, weighted_bipred_idc
    bw.se(qp - 26)  # pic_init_qp_minus26
    bw.se(0)  # pic_init_qs_minus26
    bw.se(chroma_qp_offset)  # chroma_qp_index_offset
    bw.write_bits(3, 0b100)  # deblocking_filter_control_present_flag only
    return nal(8, 3, bw.finish())


def recovery_point(count: int) -> bytes:
    """Signal exact recovery after count pictures (H.264 clause D.1.7)."""
    bw = BitWriter()
    bw.ue(count)
    bw.write_bits(4, 0b1000)  # exact match, unbroken link, no slice group change
    # The odd length of ue(v) means the payload always needs alignment.
    payload = bw.finish()
    return nal(6, 0, bytes([6, len(payload)]) + payload + b"\x80")
