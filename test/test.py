# SPDX-License-Identifier: Apache-2.0
#
# Tiny Tapeout smoke test for D_chip (runs on RTL and on the gate-level netlist).
#
# It boots the real flight firmware from a model of the QSPI flash and checks,
# from the pins only, that:
#   1. the CPU runs and the UART prints the banner with the chip ID,
#   2. the ESC outputs are silent before the firmware enables them,
#   3. all four ESC pins then carry 1000 us "motor stopped" pulses every 2500 us,
#   4. the I2C master talks, sees that no sensor answers, and the firmware says so.
#
# The full flight test (physics model, failsafes, ...) is test/tb_soc.sv.

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles, FallingEdge, RisingEdge, Timer, with_timeout
from cocotb.utils import get_sim_time

CLK_PS = 15626                 # 64 MHz (period must be an even number of ps)
BIT_NS = 556 * CLK_PS / 1000   # one UART bit: 556 clocks = 115108 baud


async def reset(dut):
    dut.ena.value = 1
    dut.ui_in.value = 0b1010_0000   # UART RX idle high, I2C SDA pulled up, RC silent
    dut.rst_n.value = 1
    await ClockCycles(dut.clk, 2)
    dut.rst_n.value = 0             # QSPI data pins now carry the latency strap
    await ClockCycles(dut.clk, 10)
    dut.rst_n.value = 1             # released just after a rising edge: clock is high
    await ClockCycles(dut.clk, 1)


async def uart_monitor(dut, lines):
    """Background task: collect every line the chip prints (without the newline)."""
    line = ""
    while True:
        await FallingEdge(dut.uart_tx)
        await Timer(round(BIT_NS * 1.5), unit="ns")
        byte = 0
        for i in range(8):
            byte |= int(dut.uart_tx.value) << i
            await Timer(round(BIT_NS), unit="ns")
        assert dut.uart_tx.value == 1, "UART stop bit missing"
        if byte == 0x0A:
            lines.append(line)
            line = ""
        else:
            line += chr(byte)


async def wait_for_line(dut, lines, text, timeout_ms):
    for _ in range(timeout_ms * 10):
        if text in lines:
            return
        await Timer(100, unit="us")
    assert text in lines, f"never saw {text!r} on the UART, got {lines}"


@cocotb.test()
async def test_boot_and_safe_outputs(dut):
    cocotb.start_soon(Clock(dut.clk, CLK_PS, unit="ps").start())
    lines = []
    cocotb.start_soon(uart_monitor(dut, lines))
    await reset(dut)

    # 2. nothing on the motor pins until the firmware decides so
    assert int(dut.esc.value) == 0, "ESC pins must be silent out of reset"

    # 1. banner with the chip ID read back from the SYS block
    await wait_for_line(dut, lines, "D_chip v1 id 44433031", 5)
    dut._log.info(f"banner: {lines[-1]!r}")

    # 3. ESC pulses: 1000 us wide, 2500 us apart, on all four pins
    await with_timeout(RisingEdge(dut.esc_any), 5, "ms")
    await ClockCycles(dut.clk, 2)
    assert int(dut.esc.value) == 0b1111
    t_rise = get_sim_time("us")
    await with_timeout(FallingEdge(dut.esc_any), 3, "ms")
    width = get_sim_time("us") - t_rise
    await ClockCycles(dut.clk, 2)
    assert int(dut.esc.value) == 0
    await with_timeout(RisingEdge(dut.esc_any), 3, "ms")
    period = get_sim_time("us") - t_rise
    dut._log.info(f"ESC pulse {width:.1f} us every {period:.1f} us")
    assert abs(width - 1000) < 2
    assert abs(period - 2500) < 2

    # 4. no sensor on the bus -> NACK -> firmware reports it and never arms
    await wait_for_line(dut, lines, "imu?", 3)
    dut._log.info("I2C ran, no sensor answered, firmware reported 'imu?'")
    assert "ARM" not in lines
