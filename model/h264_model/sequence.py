# Copyright 2026 Mark Gajevskis
# SPDX-License-Identifier: Apache-2.0

"""Picture requests, reference memory and rate control across a sequence."""

from collections.abc import Iterable
from dataclasses import dataclass
from itertools import zip_longest
from numbers import Integral

import numpy as np

from .intra_decision import Planes
from .picture import encode_picture
from .quantisation import limit_chroma_qp_offset
from .rate_control import RateController, RateSettings
from .rows import PictureRows, check_rows

MIN_WIDTH_MBS = 4
MAX_WIDTH_MBS = 126
MIN_HEIGHT_MBS = 3
MAX_HEIGHT_MBS = 543
MAX_MACROBLOCKS = 8192


def check_size(width: int, height: int) -> None:
    """Check the visible luma dimensions in pixels against the hardware limits."""
    if width % 32 or height % 2:
        raise ValueError("width must be a multiple of 32 and height must be even")
    w, h = int(width) // 16, (int(height) + 15) // 16
    if not MIN_WIDTH_MBS <= w <= MAX_WIDTH_MBS:
        raise ValueError(f"width in macroblocks must be between {MIN_WIDTH_MBS} and {MAX_WIDTH_MBS}")
    if not MIN_HEIGHT_MBS <= h <= MAX_HEIGHT_MBS:
        raise ValueError(f"height in macroblocks must be between {MIN_HEIGHT_MBS} and {MAX_HEIGHT_MBS}")
    if w * h > MAX_MACROBLOCKS:
        raise ValueError(f"a picture can contain at most {MAX_MACROBLOCKS} macroblocks")


@dataclass(frozen=True)
class PictureRequest:
    """Inputs for one picture. A missing rate selects constant QP.

    The signed five-bit chroma offset takes effect only on pictures that carry a PPS.
    """

    frame_is_p: bool
    frame_num: int = 0
    idr_pic_id: int = 0
    qp: int = 30
    rate: RateSettings | None = None
    frame_gap: int = 0
    rc_reset: bool = False
    slice_rows: int = 0
    refresh_rows: int = 0
    drop: bool = False
    chroma_qp_offset: int = 0


@dataclass
class SequenceResult:
    """Annex B bytes, picture boundaries and filtered 4:2:0 reference pictures.

    The reference pictures hold whole macroblocks. For a height that is no multiple of 16 they
    end with lines that a decoder cuts off before display.
    """

    stream: bytes
    pictures: list[bytes]
    reconstruction: list[Planes]


def _validate(request: PictureRequest, previous: PictureRequest | None) -> PictureRequest:
    if not all(
        isinstance(flag, (Integral, np.bool_)) and flag in (0, 1)
        for flag in (request.frame_is_p, request.rc_reset, request.drop)
    ):
        raise ValueError("frame_is_p, rc_reset and drop must be boolean inputs")
    if not isinstance(request.qp, Integral) or not 0 <= request.qp <= 63:
        raise ValueError("qp must be an integer from 0 to 63")
    if not isinstance(request.chroma_qp_offset, Integral) or not -16 <= request.chroma_qp_offset <= 15:
        raise ValueError("chroma_qp_offset must be an integer from -16 to 15")
    if request.frame_is_p and previous and previous.qp != request.qp:
        raise ValueError("qp can change only on an IDR picture")
    if request.rc_reset and request.frame_is_p:
        raise ValueError("rc_reset requires an IDR picture")
    if not isinstance(request.frame_gap, Integral) or not 0 <= request.frame_gap <= 255:
        raise ValueError("frame_gap must be an integer from 0 to 255 (255 stands for more)")
    if not isinstance(request.frame_num, Integral) or not 0 <= request.frame_num <= 15:
        raise ValueError("frame_num must be an integer from 0 to 15")
    if not isinstance(request.idr_pic_id, Integral) or not 0 <= request.idr_pic_id <= 15:
        raise ValueError("idr_pic_id must be an integer from 0 to 15")
    if request.rate is not None and not isinstance(request.rate, RateSettings):
        raise ValueError("rate must be RateSettings or None")
    check_rows(request.slice_rows, request.refresh_rows)
    return PictureRequest(
        bool(request.frame_is_p),
        int(request.frame_num),
        int(request.idr_pic_id),
        int(request.qp),
        request.rate,
        int(request.frame_gap),
        bool(request.rc_reset),
        int(request.slice_rows),
        int(request.refresh_rows),
        bool(request.drop),
        int(request.chroma_qp_offset),
    )


def _check_numbers(req: PictureRequest, previous: PictureRequest | None, last_idr: int | None) -> None:
    if req.frame_is_p:
        if previous is None:
            raise ValueError("the first picture must be IDR")
        if req.frame_num != (previous.frame_num + 1) % 16:
            raise ValueError("P frame_num must follow the previous frame_num modulo 16")
    elif req.frame_num != 0:
        raise ValueError("IDR frame_num must be 0")
    elif req.idr_pic_id == last_idr:
        raise ValueError("idr_pic_id must differ from the previous IDR picture's idr_pic_id")


def _check_planes(frame: Planes, shape: tuple[int, int] | None) -> None:
    if not isinstance(frame, (tuple, list)) or len(frame) != 3:
        raise ValueError("a frame must contain three planes (Y, Cb, Cr)")
    if any(not isinstance(p, np.ndarray) or p.ndim != 2 or p.dtype != np.uint8 for p in frame):
        raise ValueError("planes must be two-dimensional uint8 arrays")
    h, w = frame[0].shape
    check_size(w, h)
    if frame[1].shape != (h // 2, w // 2) or frame[2].shape != frame[1].shape:
        raise ValueError("4:2:0 requires Cb and Cr at half the luma width and height")
    if shape and shape != (h, w):
        raise ValueError("all pictures must have the same size")


def _whole_macroblocks(frame: Planes) -> tuple[Planes, int]:
    """Repeat the last line of each plane up to a multiple of 16 luma lines and count the luma copies."""
    copies = -frame[0].shape[0] % 16
    if not copies:
        return frame, 0
    luma, cb, cr = frame
    return (
        np.pad(luma, ((0, copies), (0, 0)), "edge"),
        np.pad(cb, ((0, copies // 2), (0, 0)), "edge"),
        np.pad(cr, ((0, copies // 2), (0, 0)), "edge"),
    ), copies


def encode_pictures(frames: Iterable[Planes], requests: Iterable[PictureRequest]) -> SequenceResult:
    """Encode one frame per port request, starting with an IDR picture.

    The height can be any even number within the limits of check_size. The encoder repeats the last
    line to fill the last macroblock row and tells the decoder to cut the copies off.
    The input QP saturates to 10 through 51. A transition into rate control
    starts a fresh history. A gap drains the buffer at the preceding rate.
    """
    if not isinstance(frames, Iterable) or not isinstance(requests, Iterable):
        raise ValueError("frames and requests must be iterables")
    previous = None
    last_idr = None
    refresh_start = 0
    chroma_qp_offset = 0
    pictures = []
    reconstruction = []
    shape = None
    reference = None
    controller = None
    for frame, req in zip_longest(frames, requests):
        if frame is None or not isinstance(req, PictureRequest):
            raise ValueError("provide exactly one PictureRequest per frame")
        req = _validate(req, previous)
        _check_numbers(req, previous, last_idr)
        if not req.frame_is_p:
            last_idr = req.idr_pic_id
        _check_planes(frame, shape)
        shape = frame[0].shape
        source, crop_bottom = _whole_macroblocks(frame)
        height, width = (n // 16 for n in source[0].shape)
        qp = min(51, max(10, req.qp))
        slice_qp = qp
        if req.rate is None:
            controller = None
        else:
            if controller is None:
                controller = RateController(width, height)
            if req.rc_reset:
                controller.reset()
            controller.leave_out(req.frame_gap)
            slice_qp = controller.start_picture(not req.frame_is_p, req.rate, qp)
        layout = PictureRows(height, req.slice_rows, req.refresh_rows if req.frame_is_p else 0, refresh_start)
        refresh_start = layout.next_start
        if layout.carries_pps(req.frame_is_p):
            chroma_qp_offset = limit_chroma_qp_offset(qp, req.chroma_qp_offset)
        unit, reference = encode_picture(
            source,
            reference if req.frame_is_p else None,
            req.frame_num,
            req.idr_pic_id,
            qp,
            slice_qp,
            controller,
            layout,
            req.drop,
            chroma_qp_offset,
            crop_bottom,
        )
        if controller:
            controller.end_picture(len(unit))
        pictures.append(unit)
        reconstruction.append(reference)
        previous = req
    if not pictures:
        raise ValueError("provide at least one picture")
    return SequenceResult(b"".join(pictures), pictures, reconstruction)
