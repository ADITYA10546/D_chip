# D_chip — a RISC-V flight-controller chip for a quadcopter

D_chip is a small system-on-chip that does the job of the ESP32/Arduino flight
controller on an F450-class quadcopter: it reads the MPU6050, reads the radio
receiver, runs the stabilisation loop and drives the four ESCs. It is laid out as a
[Tiny Tapeout](https://tinytapeout.com) project for the SkyWater 130 nm process.

```
            +--------------------------- D_chip ---------------------------+
  QSPI      |  +---------+   data bus   +-----------+                      |
  flash/RAM<-->| TinyQV  |<------------>| SYS  regs |--> LED               |
  (Pmod)    |  | RV32EC  |              | UART      |<-> telemetry/tuning  |
            |  +---------+              | ESC PWM x4|--> 4 ESCs            |
            |       ^ 1 us tick         | RC capture|<-- 5 receiver chans  |
            |  +----------+             | I2C + IMU |<-> MPU6050           |
            |  | timebase |--us/ms----->| FAILSAFE  |--kill--> ESC PWM     |
            |  +----------+             +-----------+                      |
            +--------------------------------------------------------------+
```

## Status

| Item | State | Evidence |
|---|---|---|
| RTL for all drone peripherals + SoC top | done | `src/` |
| Peripheral unit tests | pass, 103 checks | `test/run_unit.sh` |
| Flight firmware (C, fixed point) | done, 12.5 kB | `fw/` |
| Full-chip flight simulation (firmware on RTL + physics model) | pass, 40 checks | `test/run_soc.sh`, log in `docs/results/tb_soc.log` |
| Tiny Tapeout smoke test (cocotb) | pass | `cd test && make` |
| Lint (Verilator `-Wall`) | no errors; only unused-bit warnings | |
| Synthesis estimate on sky130 | 7 828 cells, 76 700 um^2, about 1 640 flip-flops | `flow/synth.ys` |
| Place-and-route to GDS | **not done yet** | runs in the Tiny Tapeout GitHub action once this is pushed to GitHub |
| Gate-level simulation | **not done yet** | same action runs `test/test.py` on the netlist |
| Test on real hardware | **not done** | needs the fabricated chip, or an FPGA |

The control gains were tuned against a simple physics model, not a real airframe.
Treat them as a starting point (see "First power-up").

## What is mine and what is reused

| Part | Source | Licence |
|---|---|---|
| `src/dc_*.v`, `src/tt_um_aditya_dchip.v`, `fw/`, `test/tb_*`, `test/mpu6050_model.v` | written for this project | Apache-2.0 |
| `src/tinyQV/` CPU core + QSPI controller, unmodified, commit `baf7d4d` | [TinyQV](https://github.com/MichaelBell/tinyQV) by Michael Bell | Apache-2.0 |
| `test/sim_qspi.v` flash/RAM model, `src/base.sdc` timing constraints | [ttsky25a-tinyQV](https://github.com/TinyTapeout/ttsky25a-tinyQV) | Apache-2.0 |
| `.github/`, `src/config.json` skeleton, `test/Makefile` skeleton | [Tiny Tapeout sky130 template](https://github.com/TinyTapeout/ttsky-verilog-template) | Apache-2.0 |

TinyQV was chosen because it is the RISC-V core designed for Tiny Tapeout: it runs
code straight from a QSPI flash, so no on-chip memory is needed, and versions of it
have been taped out on several Tiny Tapeout shuttles.

## The drone-specific hardware

| Block | What it does | Why it is hardware and not firmware |
|---|---|---|
| `dc_esc_pwm` | 4 ESC pulses, 1 us resolution, 400 Hz frame; new widths taken only at a frame boundary | exact pulse timing; and it contains the safety gate |
| `dc_failsafe` | watchdog: no "kick" for 25 ms -> all motors forced to 1000 us and ARM cleared | must still work when the CPU has crashed |
| `dc_i2c_imu` | I2C master that reads the 14-byte MPU6050 block by itself at every PWM frame | sampling at an exact rate with zero software jitter |
| `dc_rc_capture` | measures 5 receiver channels (PWM) or one PPM stream; rejects implausible pulses; detects a dead link | microsecond measurements on 5 pins at once |
| `dc_uart` | 115200 8N1 for telemetry and gain tuning | |
| `dc_timebase` | 1 us and 1 ms ticks from the clock | shared by everything above |

Safety rules that are enforced by gates, not by code:

1. After reset the ESC pins are silent until the firmware enables them.
2. ARM can only be set while the watchdog is running and healthy.
3. A watchdog trip clears ARM and sends 1000 us to every motor at once; it stays that way until the firmware explicitly clears the trip, kicks again and re-arms.

## Pins

| Pin | Dir | Function | Pin | Dir | Function |
|---|---|---|---|---|---|
| `ui[0]` | in | RC ch1 roll (or PPM) | `uo[0]` | out | UART TX |
| `ui[1]` | in | RC ch2 pitch | `uo[1]` | out | ESC motor 1, front right, CCW |
| `ui[2]` | in | RC ch3 throttle | `uo[2]` | out | ESC motor 2, rear right, CW |
| `ui[3]` | in | RC ch4 yaw | `uo[3]` | out | ESC motor 3, rear left, CCW |
| `ui[4]` | in | RC ch5 arm switch | `uo[4]` | out | ESC motor 4, front left, CW |
| `ui[5]` | in | I2C SDA (read) | `uo[5]` | out | I2C SCL |
| `ui[6]` | in | spare | `uo[6]` | out | I2C SDA (drive, via diode) |
| `ui[7]` | in | UART RX | `uo[7]` | out | status LED |
| `uio[7:0]` | io | QSPI Pmod: flash + PSRAM, standard TinyQV pinout | | | |

## Register map

All registers are 32-bit, at `0x8000000 + offset`. Details are in the header comment of each source file and in `fw/dchip.h`.

| Offset | Block | Registers |
|---|---|---|
| `0x000` | SYS | ID (`0x44433031`), TICKDIV, LED, GPIO_IN |
| `0x040` | UART | DATA, STATUS, DIV |
| `0x080` | ESC | CTRL, FLAGS, PERIOD, SAFE, DUTY0..3 |
| `0x0C0` | RC | CH0..CH4, STATUS, CFG |
| `0x100` | IMU | CMD/STATUS, DIV, CLEAR, DATA0..6 (at `0x110`) |
| `0x140` | FAILSAFE | KICK/STATUS, CFG |

## Running the tests

Tools: Icarus Verilog, Verilator 5, Python with `cocotb==2.1.0`.

| Command | What it checks | Time |
|---|---|---|
| `test/run_unit.sh` | each peripheral alone: PWM + failsafe, RC capture, I2C against an MPU6050 model, UART | seconds |
| `test/run_soc.sh` | the whole chip running the firmware and flying a simulated quad through 11 scenarios | 6 min |
| `cd test && make` | Tiny Tapeout smoke test: boot, banner, safe ESC pulses, I2C NACK handling | 1 min |
| `yosys -s flow/synth.ys` | size estimate (needs `sky130_fd_sc_hd__tt_025C_1v80.lib` in `flow/`) | 15 s |

What the full-chip test showed (`docs/results/tb_soc.log`):

| Scenario | Result |
|---|---|
| Boot, find IMU, calibrate gyro | ready 111 ms after reset (simulation uses a short calibration) |
| Start tilted 15 deg / -10 deg, raise throttle | level within 2 deg after 0.9 s |
| Roll stick +200 us (asks for 12 deg) | settles at 11.7 deg, pitch stays within 0.1 deg |
| Pitch stick -200 us (asks for -12 deg) | settles at -11.5 deg |
| 0.15 N m gust for 100 ms | 2.2 deg peak, back to level |
| Yaw stick | turns the right way while staying level |
| Gain change over UART in flight | accepted; malformed command rejected |
| Loop timing | maths finished 0.69 ms into the 2.5 ms frame, no sample ever missed |
| Sensor unplugged in flight | fault detected and motors stopped 20 ms later |
| Radio lost in flight | holds level, ramps throttle down, then stops |
| Firmware destroyed in flight | hardware watchdog stops all motors within 35 ms |

## Firmware

`fw/main.c` is a self-levelling ("angle mode") controller for a quad-X frame:
complementary filter -> angle P loop -> rate PID loop -> mixer. Everything is
fixed point because TinyQV has no FPU and no divider.

Build with any recent clang/LLVM: `make -C fw TOOLS=/path/to/llvm/bin/`.
The committed `fw/dchip_fw.hex` / `.bin` is what the tests use and what goes into the flash.

UART, 115200 8N1:

| You send | Chip answers |
|---|---|
| `S` + newline | `gains kpAng kpRate kiRate kdRate kpYaw kiYaw` (hex) |
| `G<index><4 hex digits>` + newline | `ok`, sets gain `index` (0..5) |
| (nothing) | `T<mode> roll pitch m1 m2 m3 m4` 12 times a second; angles are 1/256 degree in hex |

## Getting the layout (GDS) and submitting

1. Create a GitHub repository and push this folder as it is.
2. In the repository settings enable GitHub Actions and Pages (source: GitHub Actions).
3. The `gds` action runs synthesis, place-and-route, DRC/LVS and the Tiny Tapeout precheck, and publishes a layout viewer. The `test` action runs the smoke test; `gl_test` repeats it on the gate-level netlist.
4. If `gds` reports that the design does not fit or misses timing, change `tiles` in `info.yaml` or `PL_TARGET_DENSITY_PCT` / `CLOCK_PERIOD` in `src/config.json`.
5. Submit the repository at [app.tinytapeout.com](https://app.tinytapeout.com) for an open shuttle.

Size: the estimate of 76 700 um^2 of cells needs **4x2 tiles** (about 53 % full before
buffers and clock tree are added). 3x2 would be about 71 % full, which is unlikely to
route at 64 MHz.

## Wiring on the drone

| Signal | Connects to | Note |
|---|---|---|
| `uo[1..4]` | ESC signal inputs | 3.3 V pulses, the same level STM32 flight controllers use; check that your ESCs respond before relying on it |
| `ui[0..4]` | receiver channels 1..5 | **receiver outputs are 5 V if it is powered from the ESC BEC: use a divider (10 k / 20 k) per channel.** The chip's pins are 3.3 V only |
| `uo[5]` | MPU6050 SCL | direct |
| `ui[5]` | MPU6050 SDA | direct |
| `uo[6]` | MPU6050 SDA through a Schottky diode (BAT54), cathode on the chip pin | lets the chip pull SDA low but never drive it high; the GY-521 board already has the pull-ups |
| `uo[0]`, `ui[7]` | USB-serial adapter or ESP32 | telemetry and tuning |
| `uio[7:0]` | Tiny Tapeout QSPI Pmod | holds `fw/dchip_fw.bin` |
| MPU6050 | VCC 3.3 V, flat, X arrow to the nose | axes and signs are described at the top of `fw/main.c` |

The QSPI read latency is set by the level on the QSPI data pins during reset
(1 = normal), exactly as in TinyQV; see the TinyQV documentation for how the Tiny
Tapeout demo board sets it.

## First power-up (when there is a real chip)

1. **Propellers off.** Keep them off until step 5 has passed.
2. Power up with the receiver on and the arm switch off. UART should print `D_chip v1 id 44433031`, `imu id 68`, `cal`, `ready`.
3. Tilt the frame by hand and watch the telemetry angles follow, with the right signs.
4. Arm at zero throttle: all motors idle. Raise the throttle a little and tilt: the low side must speed up.
5. Switch the transmitter off: motors must ramp down and stop. To see the hardware watchdog on the bench, flash a test build that stops kicking it after arming (add `for (;;) {}`): the motors must stop within 25 ms.
6. Only then fit propellers, tether the frame, and tune the gains over UART starting from lower values.

## Known limits

- No barometer, GPS or magnetometer: this is attitude stabilisation only.
- I2C uses a push-pull clock, so sensors that stretch the clock are not supported (the MPU6050 does not).
- The firmware polls; the interrupt lines are wired (IMU done, UART RX) but untested.
- Gains are not stored anywhere: a change over UART lasts until reset. Put final values in `fw/main.c`.
