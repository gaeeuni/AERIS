#!/bin/bash
# Build the Zybo application without the Vitis IDE.
#   1) create the platform once:  xsct ../scripts/create_platform.tcl
#   2) then:                      bash build.sh
# XILINX_VITIS must point to the Vitis 2023.1 folder (e.g. C:/Xilinx/Vitis/2023.1).
set -e
cd "$(dirname "$0")"
: "${XILINX_VITIS:?set XILINX_VITIS to your Vitis 2023.1 folder}"
if command -v cygpath >/dev/null; then V=$(cygpath -u "$XILINX_VITIS"); else V=$XILINX_VITIS; fi
export PATH="$V/gnu/aarch32/nt/gcc-arm-none-eabi/bin:$PATH"
P=${BSP:-../ws/aeris_platform/export/aeris_platform/sw/aeris_platform/freertos10_xilinx_domain}
F="-mcpu=cortex-a9 -mfpu=vfpv3 -mfloat-abi=hard"
mkdir -p build
for f in src/*.c; do arm-none-eabi-gcc -Wall -O2 -g -c $F $EXTRA -I"$P/bspinclude/include" -o build/$(basename ${f%.c}).o $f; done
arm-none-eabi-gcc $F -Wl,-build-id=none -specs=src/Xilinx.spec -Wl,-T -Wl,src/lscript.ld -L"$P/bsplib/lib" -o build/aeris_app.elf build/*.o -Wl,--start-group,-lxil,-lfreertos,-lgcc,-lc,--end-group -Wl,--start-group,-lxil,-llwip4,-lgcc,-lc,--end-group
arm-none-eabi-size build/aeris_app.elf
