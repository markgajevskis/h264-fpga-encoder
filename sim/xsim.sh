#!/bin/sh
# Copyright 2026 Mark Gajevskis
# SPDX-License-Identifier: Apache-2.0

# Simulates the encoder with the self-checking test bench in Vivado's simulator:
# the same eight runs as `make`. xvlog, xelab and xsim must be on the path
# (source settings64.sh of the Vivado installation first). Tested with 2025.2.1.
# The path of the repository must not contain spaces.
# usage: ./xsim.sh [output directory]
set -e
here=$(cd "$(dirname "$0")" && pwd)
root=$(cd "$here/.." && pwd)
out=${1:-$here/build/xsim}
mkdir -p "$out"
cd "$out"

xvlog -sv $(sed -n "s|^\(rtl/.*\.sv\)\$|$root/\1|p" "$root/filelist.f") \
    "$here/tb_h264_enc_720p.sv" > xvlog.log

for axi4 in 0 1; do
    xelab -timescale 1ns/1ps -generic_top "AXI4=$axi4" -s "sim_$axi4" tb_h264_enc_720p > "xelab_$axi4.log"
    for run in "cqp_128x80 0" "rc_128x80 50000" "refresh_128x80 0" "chroma_128x80 0"; do
        set -- $run
        xsim "sim_$axi4" -R -testplusarg "vec=$here/vectors/$1" -testplusarg "reset_at=$2" > "xsim_${axi4}_$1.log"
        log="xsim_${axi4}_$1.log"
        grep '^TEST' "$log" || tail -20 "$log"
        # The exit code of xsim alone does not tell whether the test passed.
        test "$(grep -c '^TEST' "$log")" = 1
        case $(grep '^TEST' "$log") in
            "TEST PASS $here/vectors/$1:"*) ;;
            *) exit 1 ;;
        esac
    done
done
