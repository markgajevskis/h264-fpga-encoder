// Copyright 2026 Mark Gajevskis
// SPDX-License-Identifier: Apache-2.0

// Position of a macroblock row in its slice and in the refreshed band.
// slice_start: first row of a slice. slice_end: last row of a slice.
// refresh: every macroblock is intra. limit_mv: the row above the band, whose vectors must not reach into or below it.
// unfiltered_top, unfiltered_next: the top edge of this row or of the next one is not deblocked.

package slice_rows_pkg;
    typedef struct packed {
        logic slice_start;
        logic refresh;
        logic limit_mv;
        logic unfiltered_top;
        logic slice_end;
        logic unfiltered_next;
    } row_flags_t;
endpackage
