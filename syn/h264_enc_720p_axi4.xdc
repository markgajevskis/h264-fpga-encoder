# Copyright 2026 Mark Gajevskis
# SPDX-License-Identifier: Apache-2.0

# Clock crossing of h264_enc_720p_axi4 between clk and axi_clk: Gray-coded FIFO
# pointers and FIFO data that is stable before it is read. The limits are for
# the delay of the path alone, without clock skew.
#
# In your own design, after the two clocks are defined, with the path of this file:
#   read_xdc -ref h264_enc_720p_axi4 syn/h264_enc_720p_axi4.xdc
# Only the crossings inside the encoder are named here. Other paths between the
# two clocks keep the analysis of your design. The names of the pins are those
# after synthesis: look for warnings about pins that Vivado does not find.
set enc_clock [get_clocks -of_objects [get_ports clk]]
set mem_clock [get_clocks -of_objects [get_ports axi_clk]]
set shorter [expr min([get_property PERIOD $enc_clock], [get_property PERIOD $mem_clock])]

# Pointers: at most the shorter period into the first register of each
# synchroniser, wg1 (write pointer) and rg1 (read pointer). The FIFOs aw, w and
# ar are written in clk, b and r in axi_clk.
set_max_delay -datapath_only -from $enc_clock -to [get_pins {u_bridge/aw_fifo/wg1_reg[*]/D u_bridge/w_fifo/wg1_reg[*]/D u_bridge/ar_fifo/wg1_reg[*]/D u_bridge/b_fifo/rg1_reg[*]/D u_bridge/r_fifo/rg1_reg[*]/D}] $shorter
set_max_delay -datapath_only -from $mem_clock -to [get_pins {u_bridge/aw_fifo/rg1_reg[*]/D u_bridge/w_fifo/rg1_reg[*]/D u_bridge/ar_fifo/rg1_reg[*]/D u_bridge/b_fifo/wg1_reg[*]/D u_bridge/r_fifo/wg1_reg[*]/D}] $shorter

# Data: at most one period of the reading clock from the memory of a FIFO to the
# logic that reads it. A word is used two of these periods after it was written,
# or later. The pins are the write clocks of the LUT RAMs inside the RAM macros.
set_max_delay -datapath_only -from [get_pins {u_bridge/aw_fifo/mem_reg*/*/CLK u_bridge/w_fifo/mem_reg*/*/CLK u_bridge/ar_fifo/mem_reg*/*/CLK}] -to $mem_clock [get_property PERIOD $mem_clock]
set_max_delay -datapath_only -from [get_pins {u_bridge/b_fifo/mem_reg*/*/CLK u_bridge/r_fifo/mem_reg*/*/CLK}] -to $enc_clock [get_property PERIOD $enc_clock]

# Resets: they act without a clock, and each domain releases them on its own.
set_false_path -to [get_pins {enc_reset_reg[*]/PRE u_bridge/core_reset_reg[*]/PRE u_bridge/mem_reset_reg[*]/PRE}]
