#!/usr/bin/env bash
# Formal checks with Yosys's built-in SAT solver (no other tools needed).
#   cham_host_spi: unbounded proof by temporal induction.
#   cham_engine:   bounded model check from reset, DEPTH clocks (default 6).
# Usage: bash formal/run.sh [depth]          (WSL / Ubuntu: sudo apt install yosys)
# The properties are in `ifdef FORMAL blocks at the end of src/cham_host_spi.v and
# src/cham_engine.v; formal/sram_formal.v models the SRAM macro.
set -uo pipefail
cd "$(dirname "$0")/.."
DEPTH=${1:-6}
mkdir -p formal/build
fail=0

echo "== cham_host_spi: induction"
yosys -q -l formal/build/host_spi.log -p "
  read_verilog -formal -sv -DFORMAL src/cham_host_spi.v
  prep -top cham_host_spi; async2sync; dffunmap
  sat -tempinduct -prove-asserts -set-assumes -set-init-zero -seq 1 -maxsteps 40" >/dev/null 2>&1
if grep -q "Induction step proven: SUCCESS" formal/build/host_spi.log; then
  echo "   PROVEN (all depths)"; else echo "   FAILED, see formal/build/host_spi.log"; fail=1; fi

echo "== cham_engine: BMC, $DEPTH clocks from reset (this takes a while)"
start=$(date +%s)
yosys -q -l formal/build/engine.log -p "
  read_verilog -formal -sv -DFORMAL formal/sram_formal.v src/cham_imem.v src/cham_engine.v
  prep -top cham_engine; flatten; memory_map; opt -fast; async2sync; dffunmap
  select cham_engine
  sat -seq $DEPTH -prove-asserts -set-assumes -set-init-zero -verify -show-ports \
      -dump_vcd formal/build/engine_cex.vcd" >/dev/null 2>&1
if grep -q "SAT proof finished - no model found: SUCCESS" formal/build/engine.log; then
  echo "   PASS ($(( $(date +%s) - start )) s)"; else
  echo "   FAILED, counterexample in formal/build/engine_cex.vcd"; fail=1; fi
exit $fail
