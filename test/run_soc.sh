#!/usr/bin/env bash
# Full-chip flight test: the real firmware on the real RTL, flying a simulated
# quadcopter (test/tb_soc.sv). Needs Verilator 5.x. Takes about 6 minutes.
#   test/run_soc.sh            run with fw/dchip_fw_sim.hex (short gyro calibration)
set -eu
cd "$(dirname "$0")/.."
mkdir -p build
verilator --binary --timing --timescale 1ns/1ps -O3 --x-assign fast --x-initial fast \
    -Wno-fatal -Wno-WIDTH -Wno-TIMESCALEMOD -Wno-UNOPTFLAT -Wno-CASEINCOMPLETE -Wno-STMTDLY \
    --top-module tb_soc -Isrc -Isrc/tinyQV \
    test/tb_soc.sv test/sim_qspi.v test/mpu6050_model.v \
    src/tt_um_aditya_dchip.v src/dc_*.v \
    src/tinyQV/tinyqv.v src/tinyQV/cpu.v src/tinyQV/core.v src/tinyQV/alu.v src/tinyQV/decode.v \
    src/tinyQV/counter.v src/tinyQV/register.v src/tinyQV/mem_ctrl.v src/tinyQV/qspi_ctrl.v \
    src/tinyQV/time.v \
    --Mdir build/vl_soc -o tb_soc -j 2 -CFLAGS "-O2" > build/vl_soc_build.log 2>&1 \
    || { echo "COMPILE FAIL tb_soc"; tail -20 build/vl_soc_build.log; exit 1; }
./build/vl_soc/tb_soc | tee build/tb_soc.log
grep -q "^PASS tb_soc" build/tb_soc.log
