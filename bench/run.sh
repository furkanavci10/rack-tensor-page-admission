#!/bin/sh
set -eu
mkdir -p build
case "${1:-1}" in 1|2) case_id="${1:-1}";; *) exit 2;; esac
cmake -S . -B build/host -DCMAKE_BUILD_TYPE=Release >/dev/null
cmake --build build/host >/dev/null
build/host/wirepack "data/input-$case_id.trace" "build/input-$case_id.mem"
rows=$(wc -l < "build/input-$case_id.mem")
iverilog -g2005 -s trace_tb -o build/wire bench/input_probe.v bench/trace_tb.v
vvp build/wire +wire="build/input-$case_id.mem" +rows="$rows"
