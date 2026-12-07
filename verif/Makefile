# Lockstep RTL-vs-golden-model tests for cham_core (IHP SRAM behavioral model included).
# Run:  make            (all tests)
#       make TESTCASE=test_random_lockstep SEEDS=50 CYCLES=4000
SIM ?= icarus
TOPLEVEL_LANG ?= verilog
SRC_DIR ?= $(PWD)/../src
SRAM_DIR ?= $(PWD)/sram_model
VERILOG_SOURCES = $(SRC_DIR)/cham_core.v $(SRC_DIR)/cham_engine.v $(SRC_DIR)/cham_imem.v $(SRC_DIR)/cham_rdmux.v \
                  $(SRAM_DIR)/RM_IHPSG13_1P_256x32_c2_bm_bist.v \
                  $(SRAM_DIR)/RM_IHPSG13_1P_core_behavioral_bm_bist.v
TOPLEVEL = cham_core
COCOTB_TOPLEVEL = cham_core
MODULE = test_core
COCOTB_TEST_MODULES = test_core
N ?= 3
export N
COMPILE_ARGS += -g2012 -DFUNCTIONAL -Pcham_core.N=$(N)
include $(shell cocotb-config --makefiles)/Makefile.sim
