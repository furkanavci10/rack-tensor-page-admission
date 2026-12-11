#!/bin/sh
set -eu
mkdir -p build
iverilog -g2005 -s recovery_order_tb -o build/recovery-order bench/recovery_order_tb.v
vvp build/recovery-order +recovery="${1:-1}"
