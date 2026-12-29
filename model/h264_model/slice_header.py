# Copyright 2026 Mark Gajevskis
# SPDX-License-Identifier: Apache-2.0

"""Slice headers (H.264 clause 7.3.3)."""

from .bitstream import BitWriter


def slice_header(
    is_p: bool,
    frame_num: int,
    idr_pic_id: int,
    qp_delta: int,
    first_mb: int = 0,
    unfiltered_top: bool = False,
) -> BitWriter:
    """Start an I or P slice with deblocking enabled and alpha and beta offsets zero."""
    bw = BitWriter()
    bw.ue(first_mb)  # first_mb_in_slice
    bw.ue(5 if is_p else 7)  # slice_type, the same for the whole picture
    bw.ue(0)  # pic_parameter_set_id
    bw.write_bits(4, frame_num if is_p else 0)
    if is_p:
        bw.write_bits(3, 0)  # default reference count and list, no memory management commands
    else:
        bw.ue(idr_pic_id)
        bw.write_bits(2, 0)  # no_output_of_prior_pics_flag, long_term_reference_flag
    bw.se(qp_delta)
    bw.ue(2 if unfiltered_top else 0)  # disable_deblocking_filter_idc
    bw.se(0)  # slice_alpha_c0_offset_div2
    bw.se(0)  # slice_beta_offset_div2
    return bw
