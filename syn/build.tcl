# Copyright 2026 Mark Gajevskis
# SPDX-License-Identifier: Apache-2.0

# Area and timing of the encoder alone, out of context, in Vivado.
#
#   vivado -mode batch -source build.tcl
#   vivado -mode batch -source build.tcl -tclargs route=1 top=h264_enc_720p_axi4
#
# Arguments, name=value:
#   top     h264_enc_720p (default) or h264_enc_720p_axi4
#   part    default xc7a100tcsg324-1
#   period  period of clk in ns (default 10.0)
#   axi_period  period of axi_clk in ns (default: that of clk)
#   generics  parameters of the top module, a list (default: none). For 1920x1080
#             "generics=W_MBS=120 H_MBS=68 CROP_BOTTOM=8 PIC1_BASE=28'h0300000"
#   route   0: synthesis only (default). 1: also place and route. A timing
#           constraint that is not met is then an error
#   margin  extra setup time in ns that placement and routing aim at (default
#           0.15), because they stop as soon as their target is met. The reports
#           and the verdict are for the real period
#   out     directory of the reports (default out_<top>), relative to the
#           current directory
# The last line gives LUTs, flip-flops, DSPs, block RAM tiles and the worst
# setup and hold slack. The exit code is 1 after an error; a critical warning
# counts as one, because Vivado goes on without a constraint that it refuses.

array set opt {top h264_enc_720p part xc7a100tcsg324-1 period 10.0 axi_period "" route 0 margin 0.15 out "" generics ""}
foreach arg $argv {
    if {![regexp {^(\w+)=(.+)$} $arg -> name value] || ![info exists opt($name)]} {
        error "unknown argument: $arg"
    }
    set opt($name) $value
}
if {$opt(out) eq ""} { set opt(out) out_$opt(top) }
if {$opt(axi_period) eq ""} { set opt(axi_period) $opt(period) }
file mkdir $opt(out)
set axi4 [expr {$opt(top) eq "h264_enc_720p_axi4"}]

set here [file dirname [file normalize [info script]]]
set root [file join $here ..]
set fd [open [file join $root filelist.f]]
foreach line [split [read $fd] \n] {
    set line [string trim $line]
    if {$line eq "" || [string match //* $line]} { continue }
    read_verilog -sv [file join $root $line]
}
close $fd

set fd [open [file join $opt(out) clocks.xdc] w]
puts $fd "create_clock -name clk -period $opt(period) \[get_ports clk\]"
if {$axi4} { puts $fd "create_clock -name axi_clk -period $opt(axi_period) \[get_ports axi_clk\]" }
close $fd
read_xdc -mode out_of_context [file join $opt(out) clocks.xdc]
if {$axi4} { read_xdc -mode out_of_context [file join $here h264_enc_720p_axi4.xdc] }

set params {}
if {$opt(generics) ne ""} { set params [list -generic $opt(generics)] }
synth_design -mode out_of_context -top $opt(top) -part $opt(part) \
    -flatten_hierarchy none -directive AlternateRoutability {*}$params
# Clock buffers for the delay of the clock nets, on parts that have these sites.
foreach {port site} {clk BUFGCTRL_X0Y0 axi_clk BUFGCTRL_X0Y1} {
    if {[llength [get_ports -quiet $port]] && [llength [get_sites -quiet $site]]} {
        set_property HD.CLK_SRC $site [get_ports $port]
    }
}
if {$opt(route)} {
    set_clock_uncertainty -setup $opt(margin) [all_clocks]
    opt_design
    place_design
    route_design
    phys_opt_design
    set_clock_uncertainty -setup 0 [all_clocks]
}

report_utilization -file [file join $opt(out) utilization.rpt]
report_utilization -hierarchical -file [file join $opt(out) hierarchy.rpt]
report_timing_summary -file [file join $opt(out) timing.rpt]
set area [report_utilization -return_string]
proc count {area name} {
    if {[regexp "\\| *${name}\[^|\]*\\| *(\[0-9.\]+)" $area -> n]} { return $n }
    return ?
}
set wns [get_property SLACK [get_timing_paths -setup]]
set whs [get_property SLACK [get_timing_paths -hold]]
puts "RESULT top=$opt(top) part=$opt(part)[expr {$opt(generics) ne "" ? " generics={$opt(generics)}" : ""}]\
period=$opt(period)[expr {$axi4 ? " axi_period=$opt(axi_period)" : ""}]\
[expr {$opt(route) ? {routed} : {synthesised}}]:\
LUT [count $area {(?:Slice|CLB) LUTs}], FF [count $area {Register as Flip Flop}],\
DSP [count $area DSPs], block RAM [count $area {Block RAM Tile}],\
setup slack $wns ns, hold slack $whs ns"
set critical [get_msg_config -count -severity {CRITICAL WARNING}]
if {$critical} { error "$critical critical warnings" }
# The verdict of the report covers setup, hold and pulse width.
set fd [open [file join $opt(out) timing.rpt]]
set timing [read $fd]
close $fd
if {$opt(route) && ![string match "*All user specified timing constraints are met.*" $timing]} {
    error "timing is not met"
}
