#!/bin/sh
# Instructions the ESP32 link adds to one pass of the flight loop, counted in
# the toolchain's RISC-V simulator with the firmware's own optimisation level.
set -e
cd "$(dirname "$0")/../.."
BIN=${TOOLCHAIN_BIN:-$HOME/vega-tools/bin}/riscv32-vega-elf
ELF=build/link_cost.elf
mkdir -p build
"$BIN-gcc" -march=rv32im_zicsr -mabi=ilp32 -mcmodel=medany ${OPT:--Og} -std=gnu11 \
    -Ihal/include -Iapp/src -Iplatform/thejas32/board tests/host/link_cost.c -o $ELF
"$BIN-run" $ELF
ON=$("$BIN-nm" $ELF | awk '/ mark_on$/{print $1}' | sed 's/^0*//')
OFF=$("$BIN-nm" $ELF | awk '/ mark_off$/{print $1}' | sed 's/^0*//')
"$BIN-run" --trace-insn --trace-file build/link_cost.trace $ELF >/dev/null
awk -v on="0x0*$ON[^0-9a-f]" -v off="0x0*$OFF[^0-9a-f]" '
    $0 ~ off { if (n > max) max = n; run = 0 }
    run { n++ }
    $0 ~ on  { n = 0; run = 1 }
    END { printf "worst esp_link_service(): %d instructions, about %d us at 100 MHz and 1 per clock\n", max, max / 100
          exit max == 0 }' build/link_cost.trace
rm -f build/link_cost.trace
