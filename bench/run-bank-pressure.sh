#!/bin/sh
set -eu
mkdir -p build
iverilog -g2005 -s bank_pressure_tb -o build/bank-pressure bench/bank_pressure_tb.v
vvp build/bank-pressure +bank="${1:-1}"
