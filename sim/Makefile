# Copyright 2026 Mark Gajevskis
# SPDX-License-Identifier: Apache-2.0

# Simulates the encoder with the self-checking test bench in Verilator 5.
#
#   make             the four 128x80 vectors through h264_enc_720p and through
#                    h264_enc_720p_axi4; a reset interrupts rc_128x80, which then starts again
#   make test_720p   two 1280x720 pictures through h264_enc_720p; makes the
#                    vector first (Python 3.10 or later with NumPy)
#   make modules     single modules (Verilator 5.036+, Python 3.10+, NumPy, pytest 7+ and cocotb 2.0.1+)
#                    The cocotb runner looks for verilator on PATH. VERILATOR selects it for other builds.
#   make lint        both top levels with the default parameters
#   make vectors     writes the 128x80 vectors again (Python as above)
#   make clean       removes what the other targets have written to BUILD
#
# Variables: LAT, STALL, SEED (options of the test bench), JOBS (compiler
# processes), VERILATOR, PYTHON, BUILD (output directory). The paths of the
# repository and of BUILD must not contain spaces.
# A passing encoder run prints TEST PASS. The module tests print a pytest summary.

VERILATOR ?= verilator
PYTHON    ?= python3
JOBS      ?= 2
LAT       ?= 20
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

.PHONY: test native axi4 test_720p modules lint vectors clean
test: native axi4

# $(call build,<width / 16>,<height / 16>,<AXI4>)
build = @mkdir -p $(@D); echo "building $(notdir $(@D))"; cd $(ROOT) && \
    $(VERILATOR) --binary --timing --timescale 1ns/1ps -j $(JOBS) -Wno-fatal \
    --top-module tb_h264_enc_720p -GW_MBS=$(1) -GH_MBS=$(2) -GAXI4=$(3) --Mdir $(@D) \
    -f $(LIST) $(BENCH) > $(@D)/build.log 2>&1 || { tail -40 $(@D)/build.log; exit 1; }

$(BUILD)/native/$(SIM): $(RTL) $(BENCH) $(LIST)
	$(call build,8,5,0)
$(BUILD)/axi4/$(SIM): $(RTL) $(BENCH) $(LIST)
	$(call build,8,5,1)
$(BUILD)/720p/$(SIM): $(RTL) $(BENCH) $(LIST)
	$(call build,80,45,0)

# $(call run,<build>,<vector>,<more options>)
# Right only with exit code 0 and exactly one line TEST, which is TEST PASS.
run = @$(BUILD)/$(1)/$(SIM) +vec=$(2) +lat=$(LAT) +stall=$(STALL) +seed=$(SEED) \
    +verilator+quiet $(3) > $(BUILD)/$(1)/run.log 2>&1; code=$$?; \
    grep '^TEST' $(BUILD)/$(1)/run.log || tail -20 $(BUILD)/$(1)/run.log; \
    test $$code = 0 && test "$$(grep -c '^TEST' $(BUILD)/$(1)/run.log)" = 1 && \
    grep -q '^TEST PASS' $(BUILD)/$(1)/run.log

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

test_720p: $(BUILD)/720p/$(SIM) $(addprefix $(BUILD)/720p/cqp_1280x720,.txt .yuv .264 .rec.yuv)
	$(call run,720p,$(BUILD)/720p/cqp_1280x720,+verbose)

# A pattern rule, so that one call makes the four files.
$(addprefix $(BUILD)/720p/cqp_%,.txt .yuv .264 .rec.yuv): $(HERE)/make_vectors.py $(MODEL)
	$(PYTHON) $< 720p --out $(@D)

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
	rm -rf -- "$$DIR/native" "$$DIR/axi4" "$$DIR/720p" "$$DIR/xsim" "$$DIR/modules"
