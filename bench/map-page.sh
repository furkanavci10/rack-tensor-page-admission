#!/bin/sh
set -eu
mkdir -p build
top=${1:-page_pads}
rtl=${2:-bench/page_pads.v}
yosys -Q -q -p "read_verilog $rtl; hierarchy -check -top $top; proc; select -assert-none t:\$dlatch t:\$adlatch; synth_ice40 -top $top -json build/page.json"
nextpnr-ice40 --hx8k --package ct256 --seed 121102 --json build/page.json --pcf bench/page.pcf --freq 60 --asc build/page.asc --report build/page.json.report >build/page.log 2>&1 || { cat build/page.log; exit 1; }
grep -E 'ICESTORM_RAM:|SB_IO:|Max frequency' build/page.log
test -s build/page.asc
