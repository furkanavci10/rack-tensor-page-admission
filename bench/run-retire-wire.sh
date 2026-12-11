#!/bin/sh
set -eu
mkdir -p build
cmake -S . -B build/host >/dev/null
cmake --build build/host >/dev/null
build/host/command_wire data/retire-commands.trace build/retire-wire.mem 7
iverilog -g2005 -s retire_wire_tb -o build/retire-wire bench/bridge_probe.v bench/retire_wire_tb.v
vvp build/retire-wire +case="${1:-1}"
