#!/bin/sh
set -eu
mkdir -p build
top=${1:-input_probe}
src=${2:-bench/input_probe.v}
yosys -Q -q -p "read_verilog $src; hierarchy -check -top $top; proc; select -assert-none t:\$dlatch t:\$adlatch; synth_ice40 -top $top -json build/pins.json"
test -s build/pins.json
echo "Yosys iCE40 synthesis: ${top}"
