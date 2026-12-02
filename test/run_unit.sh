#!/usr/bin/env bash
# Runs the four peripheral unit tests with Icarus Verilog. Usage: test/run_unit.sh
set -u
cd "$(dirname "$0")/.."
mkdir -p build
fail=0
run() {  # name, files...
    name=$1; shift
    if ! iverilog -g2012 -Wall -o build/$name.vvp "$@" 2> build/$name.compile.log; then
        echo "COMPILE FAIL $name"; cat build/$name.compile.log; fail=1; return
    fi
    vvp -n build/$name.vvp | tee build/$name.log | grep -vE "^\s*$"
    grep -q "^PASS $name" build/$name.log || fail=1
}
run tb_esc_failsafe test/tb_esc_failsafe.v src/dc_timebase.v src/dc_esc_pwm.v src/dc_failsafe.v
run tb_rc_capture   test/tb_rc_capture.v   src/dc_timebase.v src/dc_rc_capture.v
run tb_i2c_imu      test/tb_i2c_imu.v      src/dc_i2c_imu.v test/mpu6050_model.v
run tb_uart         test/tb_uart.v         src/dc_uart.v
exit $fail
