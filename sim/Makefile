# Copyright 2026 Mark Gajevskis
# SPDX-License-Identifier: Apache-2.0

# Simulates the encoder with the self-checking test bench in Verilator 5.
#
#   make             the four 128x80 vectors and crop_128x72 through h264_enc_720p and through
#                    h264_enc_720p_axi4; a reset interrupts rc_128x80, which then starts again
#                    crop_128x72 has a fixed line period on the native port
#   make test_720p   two 1280x720 pictures through h264_enc_720p; makes the
#                    vector first (Python 3.10 or later with NumPy)
#   make test_1080p  as test_720p with 1920x1080 pictures and a slice in every macroblock row
#   make modules     single modules (Verilator 5.036+, Python 3.10+, NumPy, pytest 7+ and cocotb 2.0.1+)
#                    The cocotb runner looks for verilator on PATH. VERILATOR selects it for other builds.
#   make lint        both top levels with the default parameters
#   make vectors     writes the five small vectors again (Python as above)
#   make clean       removes what the other targets have written to BUILD
#
# Variables: LAT, READS, WRITES, STALL, SEED (options of the test bench), JOBS
# (compiler processes), VERILATOR, PYTHON, BUILD (output directory). The paths of
# the repository and of BUILD must not contain spaces.
# Every version of the core needs a BUILD of its own: make compares the times of files,
# and those from an archive can be older than what another version has built.
# A passing encoder run prints TEST PASS. The module tests print a pytest summary.

VERILATOR ?= verilator
PYTHON    ?= python3
JOBS      ?= 2
LAT       ?= 20
READS     ?= 64
WRITES    ?= 32
STALL     ?= 25
SEED      ?= 1

HERE  := $(abspath $(dir $(lastword $(MAKEFILE_LIST))))
BUILD ?= $(HERE)/build
override BUILD := $(abspath $(BUILD))
ifneq ($(words $(BUILD)),1)
$(error BUILD must be one directory without spaces in its path)
endif
# filelist.f is relative to the directory above this one.
ROOT  := $(abspath $(HERE)/..)
LIST  := $(ROOT)/filelist.f
RTL   := $(addprefix $(ROOT)/,$(filter %.sv,$(shell cat $(LIST))))
MODEL := $(wildcard $(ROOT)/model/h264_model/*.py)
BENCH := $(HERE)/tb_h264_enc_720p.sv
SIM   := Vtb_h264_enc_720p

.PHONY: test native axi4 crop test_720p test_1080p modules lint vectors clean
test: native axi4 crop

# $(call build,<width / 16>,<coded height / 16>,<AXI4>,<bottom crop>)
build = @mkdir -p $(@D); echo "building $(notdir $(@D))"; cd $(ROOT) && \
    $(VERILATOR) --binary --timing --timescale 1ns/1ps -j $(JOBS) -Wno-fatal -Werror-USERFATAL \
    --top-module tb_h264_enc_720p -GW_MBS=$(1) -GH_MBS=$(2) -GAXI4=$(3) -GCROP_BOTTOM=$(4) \
    --Mdir $(@D) \
    -f $(LIST) $(BENCH) > $(@D)/build.log 2>&1 || { tail -40 $(@D)/build.log; exit 1; }

$(BUILD)/native/$(SIM): $(RTL) $(BENCH) $(LIST)
	$(call build,8,5,0,0)
$(BUILD)/axi4/$(SIM): $(RTL) $(BENCH) $(LIST)
	$(call build,8,5,1,0)
$(BUILD)/720p/$(SIM): $(RTL) $(BENCH) $(LIST)
	$(call build,80,45,0,0)
$(BUILD)/crop_native/$(SIM): $(RTL) $(BENCH) $(LIST)
	$(call build,8,5,0,8)
$(BUILD)/crop_axi4/$(SIM): $(RTL) $(BENCH) $(LIST)
	$(call build,8,5,1,8)
$(BUILD)/1080p/$(SIM): $(RTL) $(BENCH) $(LIST)
	$(call build,120,68,0,8)

# The parts of the line TEST PASS behind the vector.
COUNTS   := [1-9][0-9]* pictures, [1-9][0-9]* bytes, slowest picture [1-9][0-9]* clocks
WAITED   := (, longest wait of a line [0-9]+ clocks)?
SETTINGS := lat [0-9]+, stall [0-9]+, seed -?[0-9]+

# $(call run,<build>,<vector>,<more options>)
# Right only with exit code 0 and exactly one line TEST: the whole line TEST PASS of this vector and port.
run = @$(BUILD)/$(1)/$(SIM) +vec=$(2) +lat=$(LAT) +reads=$(READS) +writes=$(WRITES) +stall=$(STALL) +seed=$(SEED) \
    +verilator+quiet $(3) > $(BUILD)/$(1)/run.log 2>&1; code=$$?; \
    grep '^TEST' $(BUILD)/$(1)/run.log || tail -20 $(BUILD)/$(1)/run.log; \
    line=$$(grep '^TEST' $(BUILD)/$(1)/run.log); begin='TEST PASS $(2): '; rest=$${line\#"$$begin"}; \
    test $$code = 0 && test "$$(grep -c '^TEST' $(BUILD)/$(1)/run.log)" = 1 && test "$$rest" != "$$line" && \
    echo "$$rest" | grep -Eqx '$(COUNTS)$(WAITED) \(AXI4 $(if $(findstring axi4,$(1)),1,0), $(SETTINGS)\)'

native: $(BUILD)/native/$(SIM)
	$(call run,native,$(HERE)/vectors/cqp_128x80)
	$(call run,native,$(HERE)/vectors/rc_128x80,+reset_at=50000)
	$(call run,native,$(HERE)/vectors/refresh_128x80)
	$(call run,native,$(HERE)/vectors/chroma_128x80)

axi4: $(BUILD)/axi4/$(SIM)
	$(call run,axi4,$(HERE)/vectors/cqp_128x80)
	$(call run,axi4,$(HERE)/vectors/rc_128x80,+reset_at=50000)
	$(call run,axi4,$(HERE)/vectors/refresh_128x80)
	$(call run,axi4,$(HERE)/vectors/chroma_128x80)

# 80 line periods of 425 clocks for 40 macroblocks.
crop: $(BUILD)/crop_native/$(SIM) $(BUILD)/crop_axi4/$(SIM)
	$(call run,crop_native,$(HERE)/vectors/crop_128x72,+line=425 +lines=80)
	$(call run,crop_axi4,$(HERE)/vectors/crop_128x72)

test_720p: $(BUILD)/720p/$(SIM) $(addprefix $(BUILD)/720p/cqp_1280x720,.txt .yuv .264 .rec.yuv)
	$(call run,720p,$(BUILD)/720p/cqp_1280x720,+verbose)

test_1080p: $(BUILD)/1080p/$(SIM) $(addprefix $(BUILD)/1080p/cqp_1920x1080,.txt .yuv .264 .rec.yuv)
	$(call run,1080p,$(BUILD)/1080p/cqp_1920x1080,+verbose)

# A pattern rule, so that one call makes the four files.
$(addprefix $(BUILD)/720p/cqp_%,.txt .yuv .264 .rec.yuv): $(HERE)/make_vectors.py $(MODEL)
	$(PYTHON) $< 720p --out $(@D)
$(addprefix $(BUILD)/1080p/cqp_%,.txt .yuv .264 .rec.yuv): $(HERE)/make_vectors.py $(MODEL)
	$(PYTHON) $< 1080p --out $(@D)

modules:
	cd $(ROOT) && BUILD="$(BUILD)" JOBS=$(JOBS) $(PYTHON) -m pytest sim/modules

lint:
	cd $(ROOT) && $(VERILATOR) --lint-only --top-module h264_enc_720p -f $(LIST)
	cd $(ROOT) && $(VERILATOR) --lint-only --top-module h264_enc_720p_axi4 -f $(LIST)

vectors:
	$(PYTHON) $(HERE)/make_vectors.py small

# The shell reads the path from a variable, so that nothing in it has a special meaning.
clean: override export DIR := $(BUILD)
clean:
	rm -rf -- "$$DIR/native" "$$DIR/axi4" "$$DIR/crop_native" "$$DIR/crop_axi4" \
	    "$$DIR/720p" "$$DIR/1080p" "$$DIR/xsim" "$$DIR/modules"
