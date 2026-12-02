# D_chip boot code for TinyQV (RV32EC).
# TinyQV starts at address 0, traps go to 4, interrupts to 8.
# SPDX-License-Identifier: Apache-2.0

    .section .boot, "ax"
    .globl _boot
_boot:
    .option push
    .option norvc
    j _start            # 0x0  reset
    j _trap             # 0x4  trap (illegal instruction, ...)
    j _trap             # 0x8  interrupt (never enabled by this firmware)
    .option pop

_start:
    li   gp, 0x1000400  # hard-wired inside TinyQV; harmless here
    li   tp, 0x8000000
    la   sp, __stack_top

    # copy initialised data from flash to RAM
    la   a0, __data_lma
    la   a1, __data_start
    la   a2, __data_end
1:  bgeu a1, a2, 2f
    lw   a3, 0(a0)
    sw   a3, 0(a1)
    addi a0, a0, 4
    addi a1, a1, 4
    j    1b

    # clear .bss
2:  la   a1, __bss_start
    la   a2, __bss_end
3:  bgeu a1, a2, 4f
    sw   zero, 0(a1)
    addi a1, a1, 4
    j    3b

4:  call main
5:  j    5b

# Anything unexpected: stop here. Nobody kicks the watchdog any more, so the
# hardware failsafe stops the motors within its timeout.
_trap:
    j    _trap

# ---------------------------------------------------------------------------
# 32 x 32 -> 32 multiply built from TinyQV's 32 x 16 multiplier (mul16).
# The compiler calls this for every '*' it cannot turn into shifts.
#   a0 * a1 = a0 * lo16(a1) + ((a0 * hi16(a1)) << 16)
# ---------------------------------------------------------------------------
    .section .text.__mulsi3, "ax"
    .globl __mulsi3
__mulsi3:
    .insn r 0x33, 0, 0x02, a2, a0, a1     # a2 = a0 * a1[15:0]
    srai a1, a1, 16
    .insn r 0x33, 0, 0x02, a0, a0, a1     # a0 = a0 * a1[31:16]
    slli a0, a0, 16
    add  a0, a0, a2
    ret
