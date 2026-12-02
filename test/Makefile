# Tiny Tapeout cocotb test (RTL and gate level). See test.py.
#   make            RTL smoke test
#   make GATES=yes  same test on the gate-level netlist (done by the GDS action)
# The bigger tests do not use cocotb: see run_unit.sh and run_soc.sh.

# defaults
SIM ?= icarus
TOPLEVEL_LANG ?= verilog
SRC_DIR = $(PWD)/../src
PROJECT_SOURCES = tt_um_aditya_dchip.v dc_timebase.v dc_esc_pwm.v dc_failsafe.v \
                  dc_rc_capture.v dc_i2c_imu.v dc_uart.v \
                  tinyQV/tinyqv.v tinyQV/cpu.v tinyQV/core.v tinyQV/alu.v tinyQV/decode.v \
                  tinyQV/counter.v tinyQV/register.v tinyQV/mem_ctrl.v tinyQV/qspi_ctrl.v \
                  tinyQV/time.v

# the flight firmware image the simulated flash holds
COMPILE_ARGS += -DPROG_FILE=\"$(PWD)/../fw/dchip_fw.hex\"

ifneq ($(GATES),yes)

# RTL simulation:
SIM_BUILD				= sim_build/rtl
COMPILE_ARGS    += -DSIM
VERILOG_SOURCES += $(addprefix $(SRC_DIR)/,$(PROJECT_SOURCES))

else

# Gate level simulation:
SIM_BUILD				= sim_build/gl
COMPILE_ARGS    += -DGL_TEST
COMPILE_ARGS    += -DFUNCTIONAL
COMPILE_ARGS    += -DUSE_POWER_PINS
COMPILE_ARGS    += -DSIM
COMPILE_ARGS    += -DUNIT_DELAY=\#1
VERILOG_SOURCES += $(PDK_ROOT)/sky130A/libs.ref/sky130_fd_sc_hd/verilog/primitives.v
VERILOG_SOURCES += $(PDK_ROOT)/sky130A/libs.ref/sky130_fd_sc_hd/verilog/sky130_fd_sc_hd.v

# this gets copied in by the GDS action workflow
VERILOG_SOURCES += $(PWD)/gate_level_netlist.v

endif

# Allow sharing configuration between design and testbench via `include`:
COMPILE_ARGS 		+= -I$(SRC_DIR)

# Include the testbench sources:
VERILOG_SOURCES += $(PWD)/tb.v $(PWD)/sim_qspi.v
TOPLEVEL = tb

# List test modules to run, separated by commas and without the .py suffix:
COCOTB_TEST_MODULES = test

# include cocotb's make rules to take care of the simulator setup
include $(shell cocotb-config --makefiles)/Makefile.sim
