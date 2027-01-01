#!/bin/sh
# Copyright 2026 Mark Gajevskis
# SPDX-License-Identifier: Apache-2.0

# Simulates the encoder with the self-checking test bench in Vivado's simulator:
# the same ten runs as `make`. xvlog, xelab and xsim must be on the path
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

# The parts of the line TEST PASS behind the vector.
counts='[1-9][0-9]* pictures, [1-9][0-9]* bytes, slowest picture [1-9][0-9]* clocks'
waited='(, longest wait of a line [0-9]+ clocks)?'
settings='lat [0-9]+, stall [0-9]+, seed -?[0-9]+'

simulate() {
    image=$1
    vec=$here/vectors/$2
    log=xsim_${image}_$2.log
    shift 2
    xsim "$image" -R -testplusarg "vec=$vec" "$@" > "$log"
    grep '^TEST' "$log" || tail -20 "$log"
    # The exit code of xsim alone does not tell whether the test passed. Right is
    # exactly one line TEST: the whole line TEST PASS of this vector and port.
    test "$(grep -c '^TEST' "$log")" = 1
    line=$(grep '^TEST' "$log")
    begin="TEST PASS $vec: "
    rest=${line#"$begin"}
    test "$rest" != "$line"
    echo "$rest" | grep -Eqx "$counts$waited \(AXI4 $axi4, $settings\)"
}

for axi4 in 0 1; do
    xelab -timescale 1ns/1ps -generic_top "AXI4=$axi4" -s "sim_$axi4" tb_h264_enc_720p > "xelab_$axi4.log"
    for run in "cqp_128x80 0" "rc_128x80 50000" "refresh_128x80 0" "chroma_128x80 0"; do
        set -- $run
        simulate "sim_$axi4" "$1" -testplusarg "reset_at=$2"
    done
    xelab -timescale 1ns/1ps -generic_top "AXI4=$axi4" -generic_top CROP_BOTTOM=8 \
        -s "crop_$axi4" tb_h264_enc_720p > "xelab_crop_$axi4.log"
    if [ "$axi4" = 0 ]; then
        simulate "crop_$axi4" crop_128x72 -testplusarg line=425 -testplusarg lines=80
    else
        simulate "crop_$axi4" crop_128x72
    fi
done
