/*
 * D_chip flight firmware (runs on the TinyQV core inside D_chip).
 *
 * Quad-X, self-levelling ("angle mode"):
 *
 *   hardware samples MPU6050 at every PWM frame (400 Hz)
 *        -> complementary filter (gyro + accelerometer) -> roll / pitch angle
 *        -> angle P controller  -> wanted rotation rate
 *        -> rate PID controller -> correction in microseconds
 *        -> mixer -> 4 ESC pulse widths
 *
 * Everything is integer / fixed point: the CPU has no FPU and no divider.
 *
 * Axes (MPU6050 mounted flat, X arrow to the nose, Z up):
 *   roll  > 0 : right side down   (gyro X positive)
 *   pitch > 0 : nose down         (gyro Y positive)
 *   yaw   > 0 : nose turns left   (gyro Z positive)
 *
 * Motors (seen from above, nose up on the page) and spin direction:
 *        M4 (CW)    M1 (CCW)
 *             \    /
 *             /    \
 *        M3 (CCW)   M2 (CW)
 *
 * Copyright (c) 2026 Aditya Vardhan
 * SPDX-License-Identifier: Apache-2.0
 */
#include <stdint.h>
#include "dchip.h"

/* ------------------------------------------------------------------ */
/* Configuration                                                       */
/* ------------------------------------------------------------------ */
#ifndef GYRO_CAL_SHIFT
#define GYRO_CAL_SHIFT   8               /* 2^8 = 256 samples = 0.64 s */
#endif
#define GYRO_CAL_SAMPLES (1 << GYRO_CAL_SHIFT)
#define GYRO_CAL_MOTION  262             /* 4 deg/s peak-to-peak allowed while calibrating */

#define LOOP_US          2500            /* PWM frame = control period: 400 Hz */
#define WDT_MS           25
#define RC_TIMEOUT_MS    100

#define MOTOR_STOP       1000
#define MOTOR_IDLE       1100
#define MOTOR_MAX        2000
#define THR_MAX          1800            /* keep headroom for stabilisation */
#define THR_IDLE_BELOW   1050
#define STICK_DEADBAND   8

#define ANGLE_PER_US     3932            /* Q16 degrees per us of stick: 30 deg at full stick */
#define YAW_RATE_PER_US  26              /* gyro LSB per us of stick: 200 deg/s at full stick */
#define RATE_MAX         16375           /* 250 deg/s in gyro LSB (65.5 LSB per deg/s) */
#define ANGLE_ERR_MAX    (60 << 16)
#define U_MAX            400             /* max correction per axis, us */
#define I_MAX            (150 << 20)     /* max integral contribution: 150 us (Q20) */
#define IMU_ERR_LIMIT    8               /* consecutive failed sensor reads before disarm */
#define FILTER_SHIFT     9               /* accelerometer weight 1/512 per sample (tau = 1.3 s) */

/* Gains. Index is what the UART command "G<index><4 hex digits>" changes.
 *   KP_ANG : rate setpoint per angle error      [LSB per (deg/1024), Q10]  295  = 4.5 (deg/s)/deg
 *   KP_RATE: us per gyro LSB, Q16               1301  = 1.3 us per deg/s
 *   KI_RATE: us per gyro LSB per sample, Q20    400   = 10 us per deg/s per second
 *   KD_RATE: us per gyro LSB change, Q16        28816 = 0.072 us per deg/s^2
 *   KP_YAW, KI_YAW: same units as the rate gains */
enum { G_KP_ANG, G_KP_RATE, G_KI_RATE, G_KD_RATE, G_KP_YAW, G_KI_YAW, G_COUNT };
static uint16_t gain[G_COUNT] = { 295, 1301, 400, 28816, 4002, 200 };
static const uint16_t gain_max[G_COUNT] = { 2047, 16383, 4095, 65535, 16383, 4095 };

enum { MODE_DISARMED, MODE_ARMED, MODE_FAILSAFE };

typedef struct { int32_t ax, ay, az, gx, gy, gz; } imu_t;
typedef struct { int32_t i_acc, prev, d_flt; } pid_t;

static pid_t   pid_roll, pid_pitch, pid_yaw;
static int32_t bias[3];
static int32_t ang_roll, ang_pitch;      /* Q16 degrees */

/* The compiler may call these for struct copies / clears. */
void *memset(void *d, int c, unsigned n)
{
    unsigned char *p = d;
    while (n--) *p++ = (unsigned char)c;
    return d;
}

void *memcpy(void *d, const void *s, unsigned n)
{
    unsigned char *p = d;
    const unsigned char *q = s;
    while (n--) *p++ = *q++;
    return d;
}

static inline int32_t clampi(int32_t v, int32_t lo, int32_t hi)
{
    return v < lo ? lo : (v > hi ? hi : v);
}

/* ------------------------------------------------------------------ */
/* UART: non-blocking transmit queue, drained whenever the CPU is idle */
/* ------------------------------------------------------------------ */
static uint8_t txbuf[256];
static uint8_t tx_head, tx_tail;         /* 8-bit indexes wrap by themselves */

static void tx_pump(void)
{
    if (tx_head != tx_tail && !(UART_STATUS & UART_TX_BUSY))
        UART_DATA = txbuf[tx_tail++];
}

static void tx_putc(char c)
{
    uint8_t next = (uint8_t)(tx_head + 1);
    if (next == tx_tail) return;         /* full: drop rather than block the control loop */
    txbuf[tx_head] = (uint8_t)c;
    tx_head = next;
}

static void tx_puts(const char *s)
{
    while (*s) tx_putc(*s++);
}

static void tx_hex(uint32_t v, int digits)
{
    for (int i = digits - 1; i >= 0; i--) {
        uint32_t d = (v >> (i << 2)) & 15u;
        tx_putc((char)(d < 10 ? '0' + d : 'a' + d - 10));
    }
}

static void tx_flush(void)
{
    while (tx_head != tx_tail) tx_pump();
    while (UART_STATUS & UART_TX_BUSY) { }
}

/* ---- tiny command parser: "G<i><hhhh>\n" sets gain i, "S\n" shows gains ---- */
static char    rx_line[8];
static uint8_t rx_len;

static int hexval(char c)
{
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    return -1;
}

static void cmd_exec(void)
{
    if (rx_line[0] == 'G' && rx_len == 6) {
        int idx = hexval(rx_line[1]);
        int32_t v = 0;
        int ok = (idx >= 0 && idx < G_COUNT);
        for (int i = 2; i < 6; i++) {
            int h = hexval(rx_line[i]);
            if (h < 0) ok = 0;
            v = (v << 4) | (h & 15);
        }
        if (ok) {
            if (v > gain_max[idx]) v = gain_max[idx];
            gain[idx] = (uint16_t)v;
            tx_puts("ok\n");
            return;
        }
    } else if (rx_line[0] == 'S' && rx_len == 1) {
        tx_puts("gains");
        for (int i = 0; i < G_COUNT; i++) { tx_putc(' '); tx_hex(gain[i], 4); }
        tx_putc('\n');
        return;
    }
    tx_puts("err\n");
}

static void rx_poll(void)
{
    if (!(UART_STATUS & UART_RX_VALID)) return;
    char c = (char)UART_DATA;
    if (c == '\n' || c == '\r') {
        if (rx_len) cmd_exec();
        rx_len = 0;
    } else if (rx_len < 7) {
        rx_line[rx_len++] = c;
    }
}

static void delay_ms(uint32_t ms)
{
    uint32_t t0 = MTIME;
    uint32_t us = ms * 1000u;
    while ((uint32_t)(MTIME - t0) < us) tx_pump();
}

/* ------------------------------------------------------------------ */
/* IMU                                                                 */
/* ------------------------------------------------------------------ */
static int imu_xfer(uint32_t cmd)        /* one blocking transaction; 1 = acknowledged */
{
    uint32_t st, guard = 0;
    IMU_CLEAR = IMU_CLR_ALL | IMU_STOP_AUTO;
    while (IMU_STATUS & IMU_BUSY) { }
    IMU_CLEAR = IMU_CLR_ALL;
    IMU_CMD = cmd;
    do {
        st = IMU_STATUS;
    } while (!(st & IMU_DONE) && ++guard < 200000u);
    return (st & IMU_DONE) && !(st & IMU_NACK);
}

static int imu_init(void)
{
    uint32_t who;
    if (!imu_xfer(IMU_WRITE(0x6B, 0x01))) return 0;      /* PWR_MGMT_1: wake, clock from gyro X */
    delay_ms(30);
    if (!imu_xfer(IMU_READ(0x75, 1))) return 0;          /* WHO_AM_I */
    who = (IMU_DATA(0) >> 8) & 0xFFu;
    tx_puts("imu id "); tx_hex(who, 2); tx_putc('\n');
    if (who == 0x00 || who == 0xFF) return 0;
    if (!imu_xfer(IMU_WRITE(0x1A, 0x03))) return 0;      /* CONFIG: 44 Hz low-pass */
    if (!imu_xfer(IMU_WRITE(0x1B, 0x08))) return 0;      /* GYRO_CONFIG: +-500 deg/s */
    if (!imu_xfer(IMU_WRITE(0x1C, 0x10))) return 0;      /* ACCEL_CONFIG: +-8 g */
    return 1;
}

/* Wait for the next hardware-timed sample. Idle time is used for the UART. */
static int sample_wait(imu_t *s)
{
    uint32_t st, guard = 0;
    for (;;) {
        st = IMU_STATUS;
        if (st & IMU_DONE) break;
        tx_pump();
        rx_poll();
        if (++guard > 20000u) {                          /* should never happen: restart sampling */
            IMU_CMD = IMU_READ(0x3B, 14) | IMU_AUTO;
            return 0;
        }
    }
    int ok = !(st & IMU_NACK);
    if (ok) {
        s->ax = (int32_t)IMU_DATA(0);
        s->ay = (int32_t)IMU_DATA(1);
        s->az = (int32_t)IMU_DATA(2);
        s->gx = (int32_t)IMU_DATA(4);
        s->gy = (int32_t)IMU_DATA(5);
        s->gz = (int32_t)IMU_DATA(6);
    }
    IMU_CLEAR = IMU_CLR_ALL;
    return ok;
}

/* asin() for a value in accelerometer units (4096 = 1 g), result in Q16 degrees.
 * asin(x) ~ x + x^3/6 : better than 0.6 deg up to 45 deg. */
static int32_t asin_q16(int32_t v)
{
    int32_t a = v < 0 ? -v : v;
    if (a > 4096) a = 4096;
    int32_t x2 = mul16(a, (uint32_t)a) >> 12;
    int32_t x3 = mul16(x2, (uint32_t)a) >> 12;
    int32_t r  = mul16(a, 917) + mul16(x3, 153);
    return v < 0 ? -r : r;
}

static int accel_trustworthy(const imu_t *s)     /* |a| within 0.75 .. 1.25 g ? */
{
    int32_t x = s->ax >> 4, y = s->ay >> 4, z = s->az >> 4;
    if (x < 0) x = -x;
    if (y < 0) y = -y;
    if (z < 0) z = -z;
    if (x > 2047 || y > 2047 || z > 2047) return 0;
    int32_t m = mul16(x, (uint32_t)x) + mul16(y, (uint32_t)y) + mul16(z, (uint32_t)z);
    return m > 36864 && m < 102400;
}

static void gyro_calibrate(void)
{
    imu_t s = { 0, 0, 0, 0, 0, 0 };
    for (;;) {
        int32_t sum[3] = { 0, 0, 0 };
        int32_t lo[3]  = {  32767,  32767,  32767 };
        int32_t hi[3]  = { -32768, -32768, -32768 };
        for (int n = 0; n < GYRO_CAL_SAMPLES; ) {
            if (!sample_wait(&s)) continue;
            int32_t g[3] = { s.gx, s.gy, s.gz };
            for (int k = 0; k < 3; k++) {
                sum[k] += g[k];
                if (g[k] < lo[k]) lo[k] = g[k];
                if (g[k] > hi[k]) hi[k] = g[k];
            }
            n++;
        }
        if (hi[0] - lo[0] < GYRO_CAL_MOTION && hi[1] - lo[1] < GYRO_CAL_MOTION &&
            hi[2] - lo[2] < GYRO_CAL_MOTION) {
            for (int k = 0; k < 3; k++)
                bias[k] = (sum[k] + (GYRO_CAL_SAMPLES >> 1)) >> GYRO_CAL_SHIFT;
            break;
        }
        tx_puts("cal: keep still\n");
    }
    ang_roll  = asin_q16(s.ay);          /* start from where gravity says we are */
    ang_pitch = asin_q16(-s.ax);
}

/* ------------------------------------------------------------------ */
/* Control                                                             */
/* ------------------------------------------------------------------ */
static void pid_reset(void)
{
    pid_roll.i_acc  = 0; pid_roll.d_flt  = 0;
    pid_pitch.i_acc = 0; pid_pitch.d_flt = 0;
    pid_yaw.i_acc   = 0; pid_yaw.d_flt   = 0;
}

/* Rate PID. sp and meas in gyro LSB, result in microseconds. */
static int32_t pid_step(pid_t *p, int32_t sp, int32_t meas, uint32_t kp, uint32_t ki, uint32_t kd)
{
    int32_t e = sp - meas;
    int32_t d = clampi(p->prev - meas, -16383, 16383);   /* derivative of the measurement:
                                                            no kick when the stick moves */
    p->prev   = meas;
    p->d_flt += (d - p->d_flt) >> 1;
    p->i_acc  = clampi(p->i_acc + mul16(clampi(e, -32767, 32767), ki), -I_MAX, I_MAX);

    int32_t u = (mul16(e, kp) >> 16) + (p->i_acc >> 20) + (mul16(p->d_flt, kd) >> 16);
    return clampi(u, -U_MAX, U_MAX);
}

static int32_t stick(uint32_t width)                     /* 1000..2000 us -> -500..+500 */
{
    int32_t v = (int32_t)width - 1500;
    if (v > -STICK_DEADBAND && v < STICK_DEADBAND) return 0;
    return clampi(v, -500, 500);
}

static void motors_write(int32_t m1, int32_t m2, int32_t m3, int32_t m4)
{
    ESC_DUTY(0) = (uint32_t)m1;
    ESC_DUTY(1) = (uint32_t)m2;
    ESC_DUTY(2) = (uint32_t)m3;
    ESC_DUTY(3) = (uint32_t)m4;
}

static int mul_selftest(void)
{
    volatile int32_t a = 12345, b = -6789, c = 70000, d = 65537;
    return (a * b == -83810205) && (c * d == 292622704) && (mul16(-3, 40000) == -120000);
}

static void fault(const char *msg)
{
    tx_puts("FAULT "); tx_puts(msg); tx_putc('\n');
    tx_flush();
    for (;;) {                                           /* fast blink, motors never enabled */
        SYS_LED = 1; delay_ms(100);
        SYS_LED = 0; delay_ms(100);
    }
}

int main(void)
{
    imu_t    s = { 0, 0, 4096, 0, 0, 0 };
    int      mode = MODE_DISARMED;
    int      arm_ready = 0;
    int      imu_err = 0;
    int32_t  fs_thr = MOTOR_STOP;
    uint32_t loop = 0;
    int32_t  m1 = MOTOR_STOP, m2 = MOTOR_STOP, m3 = MOTOR_STOP, m4 = MOTOR_STOP;

    SYS_LED = 1;
    tx_puts("\nD_chip v1 id ");
    tx_hex(SYS_ID, 8);
    tx_putc('\n');
    tx_flush();

    if (SYS_ID != CHIP_ID) fault("id");
    if (!mul_selftest())   fault("mul");

    /* ESCs want to see "motor stopped" pulses while they boot. */
    ESC_PERIOD = LOOP_US;
    ESC_SAFE   = MOTOR_STOP;
    motors_write(MOTOR_STOP, MOTOR_STOP, MOTOR_STOP, MOTOR_STOP);
    ESC_CTRL   = ESC_OUT_EN;
    RC_CFG     = (RC_TIMEOUT_MS << 8);                   /* PWM mode */

    while (!imu_init()) {
        tx_puts("imu?\n");
        tx_flush();
        delay_ms(200);
    }

    IMU_CMD = IMU_READ(0x3B, 14) | IMU_AUTO;             /* hardware now samples every frame */
    tx_puts("cal\n");
    gyro_calibrate();
    tx_puts("ready\n");

    FS_CFG  = WDT_MS;
    FS_KICK = FS_CLEAR_MAGIC;

    for (;;) {
        /* ---- 1. wait for the sample the hardware took at the frame start ---- */
        int ok = sample_wait(&s);
        FS_KICK = FS_KICK_MAGIC;                         /* "I am alive" */
        if (ok) imu_err = 0;
        else if (imu_err < 255) imu_err++;

        int32_t gx = s.gx - bias[0];
        int32_t gy = s.gy - bias[1];
        int32_t gz = s.gz - bias[2];

        /* ---- 2. attitude: integrate gyro, pull slowly towards the accelerometer ----
         * angle += rate * dt ; with 65.5 LSB per deg/s and dt = 2.5 ms that is
         * 2.5013 / 65536 deg per LSB, i.e. (g * 5) / 2 in Q16 degrees. */
        ang_roll  += ((gx << 2) + gx) >> 1;
        ang_pitch += ((gy << 2) + gy) >> 1;
        if (ok && accel_trustworthy(&s)) {
            ang_roll  += (asin_q16(s.ay)  - ang_roll)  >> FILTER_SHIFT;
            ang_pitch += (asin_q16(-s.ax) - ang_pitch) >> FILTER_SHIFT;
        }

        /* ---- 3. radio ---- */
        int      rc_ok  = !(RC_STATUS & RC_LOST);
        int32_t  thr    = clampi((int32_t)RC_CH(2), 1000, 2000);
        int32_t  roll_s = stick(RC_CH(0));
        int32_t  pit_s  = stick(RC_CH(1));
        int32_t  yaw_s  = stick(RC_CH(3));
        int      arm_sw = RC_CH(4) > 1500u;

        /* ---- 4. mode logic ---- */
        int disarm = 0;
        switch (mode) {
        case MODE_DISARMED:
            if (rc_ok && !arm_sw) arm_ready = 1;         /* switch must be seen off first,
                                                            so a returning link never re-arms */
            if (rc_ok && arm_sw && arm_ready && thr < THR_IDLE_BELOW && imu_err == 0) {
                ESC_CTRL = ESC_OUT_EN | ESC_ARM;         /* hardware refuses if watchdog unhappy */
                if (ESC_CTRL & ESC_ARMED) {
                    mode = MODE_ARMED;
                    arm_ready = 0;
                    pid_reset();
                    tx_puts("ARM\n");
                }
            }
            break;
        case MODE_ARMED:
            if (!rc_ok) {
                mode   = MODE_FAILSAFE;
                fs_thr = thr < 1500 ? thr : 1500;
                tx_puts("FAILSAFE\n");
            } else if (!arm_sw) {
                disarm = 1;
            }
            break;
        default:                                         /* MODE_FAILSAFE: level, sink, stop */
            if (rc_ok) {
                mode = MODE_ARMED;
                tx_puts("LINK\n");
            } else {
                fs_thr -= 1;                             /* 400 us per second */
                if (fs_thr <= MOTOR_IDLE) disarm = 1;
            }
            break;
        }
        if (mode != MODE_DISARMED) {
            if (imu_err >= IMU_ERR_LIMIT)       { disarm = 1; tx_puts("IMU FAULT\n"); }
            else if (!(ESC_CTRL & ESC_ARMED))   { disarm = 1; tx_puts("HW KILL\n"); }
        }
        if (disarm) {
            ESC_CTRL = ESC_OUT_EN;
            mode = MODE_DISARMED;
            tx_puts("DISARM\n");
        }

        /* ---- 5. control ---- */
        if (mode == MODE_DISARMED) {
            m1 = m2 = m3 = m4 = MOTOR_STOP;
        } else {
            int32_t t;
            if (mode == MODE_FAILSAFE) { t = fs_thr; roll_s = 0; pit_s = 0; yaw_s = 0; }
            else                       { t = thr > THR_MAX ? THR_MAX : thr; }

            if (t < THR_IDLE_BELOW) {
                /* throttle at the bottom: just idle, do not wind up the integrators */
                pid_reset();
                m1 = m2 = m3 = m4 = MOTOR_IDLE;
            } else {
                /* angle loop */
                int32_t er = clampi(mul16(roll_s, ANGLE_PER_US) - ang_roll,  -ANGLE_ERR_MAX, ANGLE_ERR_MAX);
                int32_t ep = clampi(mul16(pit_s,  ANGLE_PER_US) - ang_pitch, -ANGLE_ERR_MAX, ANGLE_ERR_MAX);
                int32_t rate_r = clampi(mul16(er >> 6, gain[G_KP_ANG]) >> 10, -RATE_MAX, RATE_MAX);
                int32_t rate_p = clampi(mul16(ep >> 6, gain[G_KP_ANG]) >> 10, -RATE_MAX, RATE_MAX);
                int32_t rate_y = -mul16(yaw_s, YAW_RATE_PER_US);     /* stick right = nose right */

                /* rate loop */
                int32_t ur = pid_step(&pid_roll,  rate_r, gx, gain[G_KP_RATE], gain[G_KI_RATE], gain[G_KD_RATE]);
                int32_t up = pid_step(&pid_pitch, rate_p, gy, gain[G_KP_RATE], gain[G_KI_RATE], gain[G_KD_RATE]);
                int32_t uy = pid_step(&pid_yaw,   rate_y, gz, gain[G_KP_YAW],  gain[G_KI_YAW],  0);

                /* mixer */
                m1 = clampi(t - ur - up - uy, MOTOR_IDLE, MOTOR_MAX);   /* front right, CCW */
                m2 = clampi(t - ur + up + uy, MOTOR_IDLE, MOTOR_MAX);   /* rear  right, CW  */
                m3 = clampi(t + ur + up - uy, MOTOR_IDLE, MOTOR_MAX);   /* rear  left,  CCW */
                m4 = clampi(t + ur - up + uy, MOTOR_IDLE, MOTOR_MAX);   /* front left,  CW  */
            }
        }
        motors_write(m1, m2, m3, m4);                    /* taken by hardware at next frame */

        /* ---- 6. housekeeping ---- */
        loop++;
        if (mode == MODE_ARMED)          SYS_LED = 1;
        else if (mode == MODE_FAILSAFE)  SYS_LED = (loop >> 4) & 1u;
        else                             SYS_LED = (loop >> 8) & 1u;

        if ((loop & 31u) == 0) {                         /* telemetry, 12.5 lines per second */
            /* "T<mode> roll pitch m1 m2 m3 m4": 16-bit hex, angles in 1/256 degree.
             * Hex because this CPU has no divider and the loop must stay short. */
            tx_putc('T');
            tx_putc((char)('0' + mode));
            tx_putc(' '); tx_hex((uint32_t)(ang_roll  >> 8), 4);
            tx_putc(' '); tx_hex((uint32_t)(ang_pitch >> 8), 4);
            tx_putc(' '); tx_hex((uint32_t)m1, 3);
            tx_putc(' '); tx_hex((uint32_t)m2, 3);
            tx_putc(' '); tx_hex((uint32_t)m3, 3);
            tx_putc(' '); tx_hex((uint32_t)m4, 3);
            tx_putc('\n');
        }
    }
}
