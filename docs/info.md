<!---

This file is used to generate your project datasheet. Please fill in the information below and delete any unused
sections.

You can also include images in this folder and reference them in the markdown. Each image must be less than
512 kb in size, and the combined size of all images must be less than 1 MB.
-->

## How it works

D_chip is a flight controller for a small quadcopter on one chip. A TinyQV RISC-V core
(RV32EC, by Michael Bell, used unmodified) runs the flight firmware from the QSPI flash on
the Tiny Tapeout QSPI Pmod. Around it are peripherals written for this project:

| Block | Address | Function |
|---|---|---|
| SYS | `0x8000000` | chip ID `DC01`, microsecond divider, LED, raw inputs |
| UART | `0x8000040` | 115200 8N1 telemetry and gain tuning |
| ESC PWM | `0x8000080` | four 1000..2000 us servo-style pulses, 400 Hz, 1 us resolution |
| RC capture | `0x80000C0` | measures five receiver channels (PWM) or one PPM stream, flags a lost link |
| I2C / IMU | `0x8000100` | I2C master that reads the 14-byte MPU6050 sample block by itself at every PWM frame |
| Failsafe | `0x8000140` | watchdog: if the firmware stops kicking it for 25 ms, all motors are forced to 1000 us |

The control loop is frame-synchronous. At the start of each 2.5 ms PWM frame the hardware
starts an I2C burst read of the accelerometer and gyro. The firmware waits for it, runs a
complementary filter, an angle loop and a rate PID loop in fixed point, and writes four new
pulse widths, which the hardware applies at the next frame boundary.

Safety is enforced in hardware: the ESC pins are silent after reset, the ARM bit can only be
set while the watchdog is healthy, and a watchdog trip clears ARM and sends "motor stop" to
all four ESCs regardless of what the CPU is doing.

## How to test

Without any drone hardware:

1. Fit the QSPI Pmod and load `fw/dchip_fw.bin` at flash address 0.
2. Run the design at 64 MHz. Hold `ui[7]` (UART RX) and `ui[5]` (SDA) high.
3. Release reset. `uo[0]` prints `D_chip v1 id 44433031` at 115200 baud.
4. `uo[1]`..`uo[4]` then carry 1000 us pulses every 2500 us.
5. With no MPU6050 connected the chip prints `imu?` five times a second and never arms.

With an MPU6050 connected it prints `imu id 68`, `cal`, `ready` and then a telemetry line
`T<mode> roll pitch m1 m2 m3 m4` twelve times a second; tilting the sensor changes roll and
pitch. Sending `S` and a newline prints the six control gains.

To arm: receiver channels on `ui[0..4]`, throttle (`ui[2]`) at 1000 us, arm switch (`ui[4]`)
from below 1500 us to above 1500 us. The LED on `uo[7]` blinks slowly when disarmed, is on
when armed and blinks fast in radio failsafe.

## External hardware

- Tiny Tapeout QSPI Pmod (flash + PSRAM) on the bidirectional pins.
- MPU6050 (GY-521 board) at 3.3 V: SCL to `uo[5]`, SDA to `ui[5]`, and SDA through a
  Schottky diode to `uo[6]` (cathode on `uo[6]`), so the chip can only pull SDA low.
- RC receiver, five channels, level-shifted to 3.3 V.
- Four ESCs with brushless motors on `uo[1..4]`.
- USB-serial adapter on `uo[0]` / `ui[7]`.
