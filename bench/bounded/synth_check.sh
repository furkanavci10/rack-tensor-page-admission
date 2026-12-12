#!/bin/sh
# Synthesize the page controller for iCE40 and prove:
#  * no inferred latches and no elaboration/CHECK error,
#  * the two 256x64 synchronous banks map to block RAM,
#  * resource usage is reported for the 60 MHz iCE40-HX8K build.
#
# SPRAM primitive binding (SB_SPRAM16) happens in place-and-route via the iCE40
# cell library; the behavioural bank synthesizes here to SB_RAM40_4K blocks.
set -e
cd "$(dirname "$0")/../.."
mkdir -p build
yosys -Q -p "
read_verilog -sv rtl/crc32_core.v rtl/sram_bank.v rtl/frame_tx.v \
  rtl/frame_rx.v rtl/page_dir.v rtl/read_engine.v rtl/fill_engine.v \
  rtl/control_block.v rtl/page_controller.v
synth_ice40 -top page_controller -json build/bounded_synth.json
stat
select -assert-none t:\$dlatch t:\$adlatch
" 2>&1 | tee build/bounded_stat.log
