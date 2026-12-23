// Copyright 2026 Mark Gajevskis
// SPDX-License-Identifier: Apache-2.0

// These constants define the encoder's memory burst interface on the core clock.
// Give a byte address aligned to DATA_BYTES and a length of one to MAX_BEATS beats
// encoded as beats minus one. Keep every burst within a single 4 KiB page.
package mem_burst_pkg;
    parameter int ADDR_W = 28;
    parameter int DATA_W = 128;
    parameter int DATA_BYTES = DATA_W / 8;
    parameter int MAX_BEATS = 16;
    // Read beats and write responses each follow command order independently.
    // Hold valid and payload until ready, except for the one-clock write response pulse.
endpackage
