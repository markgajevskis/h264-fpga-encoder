# Copyright 2026 Mark Gajevskis
# SPDX-License-Identifier: Apache-2.0

"""Bit packing, Exp-Golomb codes and Annex B framing (H.264 clauses 7.3.1 and 9.1)."""


def signed_code(value: int) -> int:
    """Map 0, 1, -1, 2, -2, ... to successive unsigned code numbers."""
    return 2 * abs(value) - int(value > 0)


class BitWriter:
    """Append syntax elements most significant bit first."""

    def __init__(self) -> None:
        self.data = bytearray()
        self.pending = 0
        self.length = 0

    def write_bits(self, width: int, value: int) -> None:
        """Append a fixed-width word, including its leading zeros."""
        if not 0 <= value < (1 << width):
            raise ValueError(f"value must fit in {width} bits")
        self.pending = (self.pending << width) | int(value)
        bits = self.length % 8 + width
        self.length += width
        while bits >= 8:
            bits -= 8
            self.data.append(self.pending >> bits)
            self.pending &= (1 << bits) - 1

    def ue(self, value: int) -> None:
        """Write ue(v) with a prefix of floor(log2(v+1)) zeros."""
        if value < 0:
            raise ValueError("ue(v) requires a nonnegative integer")
        word = int(value) + 1
        self.write_bits(2 * word.bit_length() - 1, word)

    def se(self, value: int) -> None:
        """Write a signed Exp-Golomb code."""
        self.ue(signed_code(value))

    def finish(self) -> bytes:
        """Append rbsp_stop_one_bit and zero padding, then return the RBSP."""
        pad = 7 - self.length % 8
        self.write_bits(pad + 1, 1 << pad)
        return bytes(self.data)


def nal(unit_type: int, priority: int, rbsp: bytes) -> bytes:
    """Prefix a NAL header and escape start-code patterns inside the payload."""
    out = bytearray([0, 0, 0, 1, (priority << 5) | unit_type])
    zeros = 0
    for byte in rbsp:
        if zeros == 2 and byte <= 3:
            out.append(3)
            zeros = 0
        out.append(byte)
        zeros = zeros + 1 if byte == 0 else 0
    return bytes(out)
