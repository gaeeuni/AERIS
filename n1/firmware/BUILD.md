# N1/N2 펌웨어 빌드 준비

대상은 두 보드 모두 NUCLEO-F103RB의 STM32F103RB입니다. 각 보드의 `firmware/Core/Inc`와 `firmware/Core/Src`에 AERIS 애플리케이션, 핀 설정, 인터럽트 처리와 FreeRTOS 설정이 들어 있습니다. 빌드할 때 공용 파일을 같은 MCU의 프로젝트에서 가져옵니다.

| 필요한 파일 | 가져오는 곳 |
|---|---|
| `Drivers/`의 STM32F1 HAL과 CMSIS | 이 저장소의 `n3/firmware/Drivers/` |
| `Core/Startup/startup_stm32f103rbtx.s`, `STM32F103RBTX_FLASH.ld`, `Core/Src/syscalls.c`, `Core/Src/system_stm32f1xx.c` | 이 저장소의 `n3/firmware/`에서 같은 경로의 파일 |
| `Core/Src/sysmem.c` | `n4/firmware/Core/Src/sysmem.c` |
| FreeRTOS Kernel 11.2.0 | 공개 커널의 `include/`, `list.c`, `queue.c`, `tasks.c`, `portable/GCC/ARM_CM3/`, `portable/MemMang/heap_4.c` |

FreeRTOS 파일은 `Middlewares/Third_Party/FreeRTOS/Source/`에 원래 상대 경로를 유지해 둡니다. 각 보드는 `Core/Inc/FreeRTOSConfig.h`를 사용합니다. `Core/Inc`, FreeRTOS의 `include/`와 GCC 포트 폴더, HAL의 `Inc/`와 `Inc/Legacy/`, CMSIS의 `Include/`와 `Device/ST/STM32F1xx/Include/`를 헤더 검색 경로에 추가합니다.

Arm GNU Toolchain에서 Cortex-M3/Thumb으로 빌드합니다. `STM32F103xB`, `USE_HAL_DRIVER`를 정의하고, C 소스는 `-std=gnu11 -Os -ffunction-sections -fdata-sections`로 컴파일합니다. 링크에는 `STM32F103RBTX_FLASH.ld`, `--specs=nano.specs --specs=nosys.specs`, `-Wl,--gc-sections`, `-lm`을 사용합니다. N1/N2 설정으로 애플리케이션의 `main.c`와 FreeRTOS 포트·힙을 각각 한 번씩 빌드합니다.

N1 결과는 `SDU.elf`, N2 결과는 `FCU.elf`로 구분합니다. Intel HEX가 필요하면 `arm-none-eabi-objcopy -O ihex SDU.elf SDU.hex` 또는 `arm-none-eabi-objcopy -O ihex FCU.elf FCU.hex`를 실행합니다. STM32CubeProgrammer에서 ST-LINK(SWD)로 해당 보드에 올리고 검증한 뒤 재시작합니다.
