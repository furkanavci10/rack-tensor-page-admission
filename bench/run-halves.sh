#!/bin/sh
set -eu
mkdir -p build
iverilog -g2005 -s read_halves_tb -o build/halves bench/read_halves_tb.v
vvp build/halves +halves="${1:-1}"
