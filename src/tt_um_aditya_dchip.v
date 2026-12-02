/*
 * D_chip - a RISC-V flight-controller SoC for a quadcopter, in Tiny Tapeout form.
 *
 *            +--------------------------- D_chip ---------------------------+
 *  QSPI      |  +---------+   data bus   +-----------+                      |
 *  flash/RAM<-->| TinyQV  |<------------>| SYS  regs |--> LED               |
 *  (uio)     |  | RV32EC  |              | UART      |<-> telemetry         |
 *            |  +---------+              | ESC PWM x4|--> 4 motors (ESCs)   |
 *            |       ^ 1 us tick         | RC capture|<-- 5 receiver chans  |
 *            |  +----------+             | I2C + IMU |<-> MPU6050           |
 *            |  | timebase |--us/ms----->| FAILSAFE  |--kill--> ESC PWM     |
 *            |  +----------+             +-----------+                      |
 *            +--------------------------------------------------------------+
 *
 * The CPU core (src/tinyQV, by Michael Bell, Apache-2.0) is used unmodified.
 * Everything named dc_* and this file is the drone-specific part.
 *
 * Pins
 *   ui_in[0..4]  RC receiver channels 1..5 (roll, pitch, throttle, yaw, arm switch)
 *                ui_in[0] is the PPM input when PPM mode is selected
 *   ui_in[5]     I2C SDA (read side)
 *   ui_in[6]     spare input (readable in GPIO_IN)
 *   ui_in[7]     UART RX
 *   uo_out[0]    UART TX
 *   uo_out[1..4] ESC signal for motors 1..4
 *   uo_out[5]    I2C SCL
 *   uo_out[6]    I2C SDA (drive side: low pulls the line down through a diode)
 *   uo_out[7]    status LED
 *   uio[7:0]     QSPI Pmod: flash + PSRAM (same pinout as TinyQV)
 *
 * Address map (all inside 0x8000000..0x80001FF, 64 bytes per block)
 *   0x8000000 SYS      0x8000040 UART     0x8000080 ESC PWM
 *   0x80000C0 RC       0x8000100 I2C/IMU  0x8000140 FAILSAFE
 *
 * Copyright (c) 2026 Aditya Vardhan
 * SPDX-License-Identifier: Apache-2.0
 */
`default_nettype none

module tt_um_aditya_dchip #(
    parameter CLOCK_MHZ = 64
) (
    input  wire [7:0] ui_in,    // Dedicated inputs
    output wire [7:0] uo_out,   // Dedicated outputs
    input  wire [7:0] uio_in,   // IOs: Input path
    output wire [7:0] uio_out,  // IOs: Output path
    output wire [7:0] uio_oe,   // IOs: Enable path (active high: 0=input, 1=output)
    input  wire       ena,      // always 1 when the design is powered
    input  wire       clk,
    input  wire       rst_n
);

    localparam [31:0] CHIP_ID = 32'h4443_3031;   // "DC01"
    localparam integer TICK_DIV_RESET_I = CLOCK_MHZ - 1;
    localparam [6:0]   TICK_DIV_RESET   = TICK_DIV_RESET_I[6:0];

    // ------------------------------------------------------------------
    // Reset: registered on the falling clock edge (same scheme as TinyQV)
    // ------------------------------------------------------------------
    /* verilator lint_off SYNCASYNCNET */
    reg rst_reg_n;
    /* verilator lint_on SYNCASYNCNET */
    always @(negedge clk) rst_reg_n <= rst_n;

    // ------------------------------------------------------------------
    // Input synchronisers: every outside signal passes through 2 flip-flops
    // ------------------------------------------------------------------
    reg [7:0] ui_sync0, ui_sync;
    always @(posedge clk) begin
        ui_sync0 <= ui_in;
        ui_sync  <= ui_sync0;
    end

    wire [4:0] rc_in  = ui_sync[4:0];
    wire       sda_i  = ui_sync[5];
    wire       rxd    = ui_sync[7];

    // ------------------------------------------------------------------
    // CPU and its QSPI memory interface
    // ------------------------------------------------------------------
    wire [3:0] qspi_data_in = {uio_in[5:4], uio_in[2:1]};
    wire [3:0] qspi_data_out;
    wire [3:0] qspi_data_oe;
    wire       qspi_clk_out;
    wire       qspi_flash_select;
    wire       qspi_ram_a_select;
    wire       qspi_ram_b_select;

    assign uio_out = {qspi_ram_b_select, qspi_ram_a_select, qspi_data_out[3:2],
                      qspi_clk_out, qspi_data_out[1:0], qspi_flash_select};
    assign uio_oe  = rst_n ? {2'b11, qspi_data_oe[3:2], 1'b1, qspi_data_oe[1:0], 1'b1} : 8'h00;

    wire [27:0] addr;
    wire [1:0]  write_n;        // 11 = no write
    wire [1:0]  read_n;         // 11 = no read
    wire        read_complete;
    wire [31:0] cpu_wdata;
    wire        data_ready;
    reg  [31:0] rdata_r;

    wire        us_tick, ms_tick;
    wire        uart_rx_valid;
    wire        imu_done;

    // Interrupt lines (optional - the flight firmware polls instead)
    wire [15:0] interrupt_req = {11'd0, imu_done, 1'b0, uart_rx_valid, 2'b00};

    /* verilator lint_off PINMISSING */
    tinyQV i_tinyqv (
        .clk(clk),
        .rstn(rst_reg_n),

        .data_addr(addr),
        .data_write_n(write_n),
        .data_read_n(read_n),
        .data_read_complete(read_complete),
        .data_out(cpu_wdata),

        .data_ready(data_ready),
        .data_in(rdata_r),

        .interrupt_req(interrupt_req),
        .time_pulse(us_tick),

        .spi_data_in(qspi_data_in),
        .spi_data_out(qspi_data_out),
        .spi_data_oe(qspi_data_oe),
        .spi_clk_out(qspi_clk_out),
        .spi_flash_select(qspi_flash_select),
        .spi_ram_a_select(qspi_ram_a_select),
        .spi_ram_b_select(qspi_ram_b_select)
    );
    /* verilator lint_on PINMISSING */

    // ------------------------------------------------------------------
    // Bus bridge
    //   write: one-clock strobe, accepted immediately
    //   read : the selected register is captured into rdata_r, the CPU is
    //          told "ready" one clock later and the value is held until
    //          the CPU says it is finished (it shifts it in 4 bits at a time)
    // ------------------------------------------------------------------
    wire       is_peri = (addr[27:11] == 17'h10000);     // 0x8000000..0x80007FF
    wire [2:0] blk     = addr[8:6];
    wire [3:0] word    = addr[5:2];

    wire       wr_any  = (write_n != 2'b11) && is_peri && (addr[10:9] == 2'b00);
    wire       rd_req  = (read_n != 2'b11);

    reg        rdata_hold;
    reg        rready_r;
    wire       rd_cap  = rd_req && !rdata_hold;          // the clock the value is captured
    reg [31:0] rdata_mux;

    always @(posedge clk) begin
        if (!rst_reg_n) begin
            rdata_hold <= 1'b0;
            rready_r   <= 1'b0;
        end else begin
            if (read_complete) rdata_hold <= 1'b0;
            if (rd_cap) begin
                rdata_hold <= 1'b1;
                rdata_r    <= rdata_mux;
            end
            rready_r <= rd_req;
        end
    end

    assign data_ready = rready_r || (write_n != 2'b11);

    wire wr_sys  = wr_any && (blk == 3'd0);
    wire wr_uart = wr_any && (blk == 3'd1);
    wire wr_esc  = wr_any && (blk == 3'd2);
    wire wr_rc   = wr_any && (blk == 3'd3);
    wire wr_imu  = wr_any && (blk == 3'd4);
    wire wr_fs   = wr_any && (blk == 3'd5);

    wire rd_uart = rd_cap && is_peri && (addr[10:9] == 2'b00) && (blk == 3'd1);

    // ------------------------------------------------------------------
    // SYS block: chip ID, microsecond divider, LED, raw inputs
    // ------------------------------------------------------------------
    reg [6:0] tick_div;
    reg       led;

    always @(posedge clk) begin
        if (!rst_reg_n) begin
            tick_div <= TICK_DIV_RESET;
            led      <= 1'b0;
        end else if (wr_sys) begin
            if (word == 4'd1) tick_div <= cpu_wdata[6:0];
            if (word == 4'd2) led      <= cpu_wdata[0];
        end
    end

    reg [31:0] rdata_sys;
    always @(*) begin
        case (word)
            4'd0:    rdata_sys = CHIP_ID;
            4'd1:    rdata_sys = {25'd0, tick_div};
            4'd2:    rdata_sys = {31'd0, led};
            4'd3:    rdata_sys = {24'd0, ui_sync};
            default: rdata_sys = 32'd0;
        endcase
    end

    dc_timebase i_timebase (
        .clk(clk), .rst_n(rst_reg_n),
        .tick_div(tick_div),
        .us_tick(us_tick), .ms_tick(ms_tick)
    );

    // ------------------------------------------------------------------
    // Peripherals
    // ------------------------------------------------------------------
    wire [31:0] rdata_uart, rdata_esc, rdata_rc, rdata_imu, rdata_fs;
    wire        uart_txd;
    wire [3:0]  esc;
    wire        frame_start;
    wire        armed;
    wire        kill, arm_allowed;
    wire        rc_lost;
    wire        scl_o, sda_o;

    dc_uart #(.CLOCK_HZ(CLOCK_MHZ * 1_000_000), .BAUD(115_200)) i_uart (
        .clk(clk), .rst_n(rst_reg_n),
        .addr(word[1:0]), .wr(wr_uart), .rd(rd_uart), .wdata(cpu_wdata), .rdata(rdata_uart),
        .rxd(rxd), .txd(uart_txd), .rx_valid_o(uart_rx_valid)
    );

    dc_esc_pwm i_esc (
        .clk(clk), .rst_n(rst_reg_n), .us_tick(us_tick),
        .addr(word[2:0]), .wr(wr_esc), .wdata(cpu_wdata), .rdata(rdata_esc),
        .kill(kill), .arm_allowed(arm_allowed),
        .esc(esc), .frame_start(frame_start), .armed(armed)
    );

    dc_rc_capture i_rc (
        .clk(clk), .rst_n(rst_reg_n), .us_tick(us_tick), .ms_tick(ms_tick),
        .rc_in(rc_in),
        .addr(word[2:0]), .wr(wr_rc), .wdata(cpu_wdata), .rdata(rdata_rc),
        .rc_lost(rc_lost)
    );

    dc_i2c_imu i_imu (
        .clk(clk), .rst_n(rst_reg_n),
        .addr(word), .wr(wr_imu), .wdata(cpu_wdata), .rdata(rdata_imu),
        .trig(frame_start),
        .scl_o(scl_o), .sda_o(sda_o), .sda_i(sda_i),
        .done_o(imu_done)
    );

    dc_failsafe i_failsafe (
        .clk(clk), .rst_n(rst_reg_n), .ms_tick(ms_tick),
        .addr(word[0]), .wr(wr_fs), .wdata(cpu_wdata), .rdata(rdata_fs),
        .rc_lost(rc_lost), .kill(kill), .arm_allowed(arm_allowed)
    );

    // ------------------------------------------------------------------
    // Read multiplexer
    // ------------------------------------------------------------------
    always @(*) begin
        if (!is_peri || addr[10:9] != 2'b00) begin
            rdata_mux = 32'hFFFF_FFFF;
        end else begin
            case (blk)
                3'd0:    rdata_mux = rdata_sys;
                3'd1:    rdata_mux = rdata_uart;
                3'd2:    rdata_mux = rdata_esc;
                3'd3:    rdata_mux = rdata_rc;
                3'd4:    rdata_mux = rdata_imu;
                3'd5:    rdata_mux = rdata_fs;
                default: rdata_mux = 32'd0;
            endcase
        end
    end

    // ------------------------------------------------------------------
    // Output pins
    // ------------------------------------------------------------------
    assign uo_out = {led, sda_o, scl_o, esc, uart_txd};

    // Inputs that are deliberately unused
    wire _unused = &{ena, uio_in[7:6], uio_in[3], uio_in[0], armed, 1'b0};

endmodule
