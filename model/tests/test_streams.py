# Copyright 2026 Mark Gajevskis
# SPDX-License-Identifier: Apache-2.0

"""Fixed random sequences covering picture sizes, rate changes and source gaps."""

from dataclasses import replace
from hashlib import sha256
from random import Random

import numpy as np

from h264_model import PictureRequest, encode_pictures, picture_requests, rate_settings
from h264_model.intra_decision import Planes


def _case(seed: int) -> tuple[list[Planes], list[PictureRequest]]:
    rng = Random(seed)
    w, h = rng.choice((4, 6, 8)), rng.randint(3, 7)
    count = rng.randint(3, 6)
    period = rng.choice((0, 3, 5))
    requests = picture_requests(count, rng.randint(0, 63), period)
    frames = []
    for i, request in enumerate(requests):
        rate = rate_settings(rng.randint(50_000, 900_000), idr_period=period) if seed % 2 else None
        requests[i] = replace(request, rate=rate, frame_gap=rng.choice((0, 1, 3, 255)))
        if i and rng.randrange(2):
            frames.append(tuple(np.roll(p, 2, axis=1) for p in frames[-1]))
        else:
            frames.append(
                tuple(
                    np.frombuffer(rng.randbytes(w * h * n * n), np.uint8).reshape(h * n, w * n)
                    for n in (16, 8, 8)
                )
            )
    return frames, requests


def test_single_slice_streams() -> None:
    """Hash each picture length, Annex B bytes and decoded Y, Cb and Cr in order."""
    digest = sha256()
    for seed in range(30):
        result = encode_pictures(*_case(seed))
        for unit, frame in zip(result.pictures, result.reconstruction, strict=True):
            digest.update(len(unit).to_bytes(4, "big"))
            digest.update(unit)
            for plane in frame:
                digest.update(plane.tobytes())
    assert digest.hexdigest() == "1ac0a69db19dbb4d5a3a3973f18a7cdc941133534bcfcff900631efc0029c28f"
