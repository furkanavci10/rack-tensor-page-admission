#!/bin/sh
set -eu
mkdir -p build
iverilog -g2005 -s page_crc_pressure_tb -o build/page-crc bench/page_crc_pressure_tb.v
vvp build/page-crc +page_crc="${1:-1}"
