#!/bin/sh
# PC tests without boards. Usage: sh run.sh      Needs STM32CubeIDE (its ARM compiler) and Python 3.
# The real C files of the boards are built for Cortex-M0 and run in thumb_sim.py, so no PC C compiler is needed.
cd "$(dirname "$0")" || exit 1
G="${ARM_GCC:-$(ls -d /c/ST/STM32CubeIDE_*/STM32CubeIDE/plugins/*gnu-tools*/tools/bin 2>/dev/null | head -1)/arm-none-eabi-gcc}"
N3=../firmware/Core N4=../../n4/firmware/Core
export PYTHONIOENCODING=utf-8
build() {
  out=$1; shift
  "$G" -mcpu=cortex-m0 -mthumb -Os -std=gnu11 -Wall --specs=nano.specs --specs=nosys.specs -nostartfiles \
    -Wl,-Ttext=0x8000,-e,_start,--no-warnings "$@" -lm -o "$out"
}
echo "== N3 <-> N4 link, fan decision, cooling fault decision"
build test_link.elf -Istub -I$N4/Src -idirafter $N4/Inc -idirafter $N3/Inc \
  sim_start.c test_link.c $N3/Src/fan_proto.c $N3/Src/therm_health.c && python thumb_sim.py test_link.elf || exit 1
echo "== N3 -> N1 -> N2 -> Zybo with the team protocol header"
build test_flight_link.elf -I$N3/Inc sim_start.c test_flight_link.c $N3/Src/fan_proto.c $N3/Src/therm_health.c \
  && python thumb_sim.py test_flight_link.elf
