#!/bin/sh
set -eu
mkdir -p build
cmake -S . -B build/host >/dev/null
cmake --build build/host >/dev/null
build/host/command_wire data/commands.trace build/packets.mem
iverilog -g2005 -s bridge_probe_tb -o build/bridge bench/bridge_probe.v bench/bridge_probe_tb.v
vvp build/bridge +bridge_case="${1:-1}"
