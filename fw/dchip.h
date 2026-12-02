/*
 * D_chip register map - the C view of the hardware in src/.
 * SPDX-License-Identifier: Apache-2.0
 */
#ifndef DCHIP_H
#define DCHIP_H

#include <stdint.h>

#define REG32(a)        (*(volatile uint32_t *)(a))

/* ---- SYS (0x8000000) ---- */
#define SYS_ID          REG32(0x8000000)   /* reads 0x44433031 "DC01" */
#define SYS_TICKDIV     REG32(0x8000004)   /* clock cycles per microsecond - 1 */
#define SYS_LED         REG32(0x8000008)
#define SYS_GPIO_IN     REG32(0x800000C)
#define CHIP_ID         0x44433031u

/* ---- UART (0x8000040) ---- */
#define UART_DATA       REG32(0x8000040)
#define UART_STATUS     REG32(0x8000044)
#define UART_DIV        REG32(0x8000048)
#define UART_TX_BUSY    0x1u
#define UART_RX_VALID   0x2u
#define UART_RX_OVERRUN 0x4u

/* ---- ESC PWM (0x8000080) ---- */
#define ESC_CTRL        REG32(0x8000080)
#define ESC_FLAGS       REG32(0x8000084)
#define ESC_PERIOD      REG32(0x8000088)
#define ESC_SAFE        REG32(0x800008C)
#define ESC_DUTY(n)     REG32(0x8000090 + 4 * (n))
#define ESC_OUT_EN      0x01u
#define ESC_ARM         0x02u
#define ESC_KILL        0x10u
#define ESC_ARMED       0x20u

/* ---- RC receiver (0x80000C0) ---- */
#define RC_CH(n)        REG32(0x80000C0 + 4 * (n))
#define RC_STATUS       REG32(0x80000D4)
#define RC_CFG          REG32(0x80000D8)
#define RC_LOST         0x100u

/* ---- I2C / IMU (0x8000100) ---- */
#define IMU_CMD         REG32(0x8000100)   /* write */
#define IMU_STATUS      REG32(0x8000100)   /* read  */
#define IMU_DIV         REG32(0x8000104)
#define IMU_CLEAR       REG32(0x8000108)
#define IMU_DATA(n)     REG32(0x8000110 + 4 * (n))
#define IMU_BUSY        0x1u
#define IMU_DONE        0x2u
#define IMU_NACK        0x4u
#define IMU_OVERRUN     0x8u
#define IMU_CLR_ALL     0xEu
#define IMU_STOP_AUTO   0x100u
#define IMU_DEV         0x68u
#define IMU_WRITE(reg, val)  (IMU_DEV | ((uint32_t)(reg) << 8) | ((uint32_t)(val) << 16))
#define IMU_READ(reg, n)     (IMU_DEV | 0x80u | ((uint32_t)(reg) << 8) | ((uint32_t)((n) - 1) << 24))
#define IMU_AUTO        0x80000000u

/* ---- Failsafe / watchdog (0x8000140) ---- */
#define FS_KICK         REG32(0x8000140)   /* write */
#define FS_STATUS       REG32(0x8000140)   /* read  */
#define FS_CFG          REG32(0x8000144)
#define FS_KICK_MAGIC   0xA5u
#define FS_CLEAR_MAGIC  0x5Au
#define FS_RUNNING      0x1u
#define FS_TRIPPED      0x2u

/* ---- TinyQV built-in microsecond timer ---- */
#define MTIME           REG32(0xFFFFF00)

/* TinyQV's 32 x 16 multiplier: returns a * (b & 0xFFFF), low 32 bits.
 * Correct for signed a as long as 0 <= b <= 65535. One instruction. */
static inline int32_t mul16(int32_t a, uint32_t b)
{
    int32_t r;
    __asm__(".insn r 0x33, 0, 0x02, %0, %1, %2" : "=r"(r) : "r"(a), "r"(b));
    return r;
}

#endif
