#!/bin/sh
# The two offline bounded checks required by the design handoff.
#
# bounded 1: real SRAM-readback grant/reject. A fully written page with a
#            matching readback CRC is granted read entitlement; a page whose
#            stored bits diverge from its declared CRC is rejected and can never
#            be read. All grant/reject signals are observed on the real
#            synchronous SRAM readback path, not on input CRC alone.
#
# bounded 2: same-slot/generation replacement. The old generation stays stable
#            while an operator holds it, a pre-declaration cancel wins, the new
#            generation is granted, and an unregistered page stays unknown.
set -e
cd "$(dirname "$0")/../.."
mkdir -p build

echo "== Bounded check 1: storage readback grant vs reject =="
iverilog -g2012 -I sim -Wall -o build/bounded_grant.vvp rtl/*.v \
    bench/bounded/bounded_grant_tb.v
vvp build/bounded_grant.vvp

echo
echo "== Bounded check 2: generation replacement, holds, cancel, unknown =="
iverilog -g2012 -I sim -Wall -o build/bounded_gen.vvp rtl/*.v \
    bench/bounded/bounded_generation_tb.v
vvp build/bounded_gen.vvp

echo
echo "== Bounded check 3: link drop discards partial frames, state retained =="
iverilog -g2012 -I sim -Wall -o build/bounded_link.vvp rtl/*.v \
    bench/bounded/bounded_link_tb.v
vvp build/bounded_link.vvp

echo
echo "== Bounded check 4: 16-cycle port stall then ordered full delivery =="
iverilog -g2012 -I sim -Wall -o build/bounded_timing.vvp rtl/*.v \
    bench/bounded/bounded_timing_tb.v
vvp build/bounded_timing.vvp

echo
echo "All bounded checks passed."
