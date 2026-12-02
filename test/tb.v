`default_nettype none
`timescale 1ns / 1ps

/* Tiny Tapeout cocotb testbench (test.py drives it).
   The chip plus a model of the QSPI Pmod holding the flight firmware.
   Used for the RTL smoke test and, unchanged, for the gate-level test. */
module tb ();

`ifndef PROG_FILE
`define PROG_FILE "../fw/dchip_fw.hex"
`endif

`ifdef DUMP
  initial begin
    $dumpfile("tb.fst");
    $dumpvars(0, tb);
    #1;
  end
`endif

  reg clk;
  reg rst_n;
  reg ena;
  reg [7:0] ui_in;
  wire [7:0] uio_in;
  wire [7:0] uo_out;
  wire [7:0] uio_out;
  wire [7:0] uio_oe;

  // convenient names for test.py
  wire       uart_tx = uo_out[0];
  wire [3:0] esc     = uo_out[4:1];
  wire       esc_any = |uo_out[4:1];
  wire       scl     = uo_out[5];
  wire       sda_out = uo_out[6];
  wire       led     = uo_out[7];

  // QSPI Pmod. While in reset the data pins carry the read-latency strap (1).
  wire [3:0] qspi_from_mem;
  wire [3:0] qspi_to_chip = rst_n ? qspi_from_mem : 4'b0001;
  assign uio_in = {2'b00, qspi_to_chip[3:2], 1'b0, qspi_to_chip[1:0], 1'b0};

  sim_qspi_pmod #(
      .ROM_BITS (15),
      .RAM_BITS (13),
      .INIT_FILE(`PROG_FILE)
  ) i_qspi (
      .qspi_data_in({uio_out[5:4], uio_out[2:1]} & {uio_oe[5:4], uio_oe[2:1]}),
      .qspi_data_out(qspi_from_mem),
      .qspi_clk(uio_out[3]),
      .qspi_flash_select(uio_out[0]),
      .qspi_ram_a_select(uio_out[6]),
      .qspi_ram_b_select(uio_out[7]),
      .debug_clk(1'b0),
      .debug_addr(25'd0),
      .debug_data()
  );

`ifdef GL_TEST
  wire VPWR = 1'b1;
  wire VGND = 1'b0;
`endif

  tt_um_aditya_dchip user_project (
`ifdef GL_TEST
      .VPWR(VPWR),
      .VGND(VGND),
`endif
      .ui_in  (ui_in),    // Dedicated inputs
      .uo_out (uo_out),   // Dedicated outputs
      .uio_in (uio_in),   // IOs: Input path
      .uio_out(uio_out),  // IOs: Output path
      .uio_oe (uio_oe),   // IOs: Enable path (active high: 0=input, 1=output)
      .ena    (ena),      // enable - goes high when design is selected
      .clk    (clk),      // clock
      .rst_n  (rst_n)     // not reset
  );

endmodule
