#!/bin/sh
set -eu
cd "$(dirname "$0")/.."
mkdir -p build
prefix=${ARM_TOOLCHAIN_PREFIX:-arm-none-eabi-}
"${prefix}gcc" -mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard \
    -std=c11 -O2 -ffp-contract=off -ffreestanding -ffunction-sections -fdata-sections \
    -Wall -Wextra -Werror -nostartfiles --specs=nano.specs --specs=nosys.specs \
    -T firmware/sram.ld -Wl,--gc-sections,-Map,build/cup_pso_sram.map \
    firmware/startup.S firmware/board.c firmware/planner.c -lm -o build/cup_pso_sram.elf
"${prefix}objcopy" -O binary build/cup_pso_sram.elf build/cup_pso_sram.bin
"${prefix}size" build/cup_pso_sram.elf
