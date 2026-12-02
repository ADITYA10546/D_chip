/*
 * D_chip - drone flight-controller SoC
 * dc_uart: plain 8N1 UART for telemetry and tuning commands.
 *
 *   idle ~~~|_start_|_d0_|_d1_| ... |_d7_|~stop~|~~~ idle     (LSB first)
 *
 * One bit lasts DIV+1 clock cycles. Reset value gives 115200 baud.
 *
 * Register map (word index = addr):
 *   0 DATA    W: send this byte (ignored while TX busy)
 *             R: last received byte, and clears RX_VALID
 *   1 STATUS  R: [0] tx_busy [1] rx_valid [2] rx_overrun     W: [2] write 1 to clear overrun
 *   2 DIV     RW [12:0] clock cycles per bit, minus 1
 *
 * Copyright (c) 2026 Aditya Vardhan
 * SPDX-License-Identifier: Apache-2.0
 */
`default_nettype none

module dc_uart #(
    parameter CLOCK_HZ = 64_000_000,
    parameter BAUD     = 115_200
) (
    input  wire        clk,
    input  wire        rst_n,

    input  wire [1:0]  addr,
    input  wire        wr,
    input  wire        rd,          // 1-clock strobe: the bus has taken rdata
    input  wire [31:0] wdata,
    output reg  [31:0] rdata,

    input  wire        rxd,         // already synchronised to clk
    output reg         txd,
    output wire        rx_valid_o
);

    localparam integer DIV_RESET_I = CLOCK_HZ / BAUD - 1;
    localparam [12:0]  DIV_RESET   = DIV_RESET_I[12:0];

    reg [12:0] div;

    // ---------------- transmitter ----------------
    reg        tx_busy;
    reg [12:0] tx_cnt;
    reg [3:0]  tx_bit;
    reg [8:0]  tx_sh;      // {stop, data}

    always @(posedge clk) begin
        if (!rst_n) begin
            tx_busy <= 1'b0;
            tx_cnt  <= 13'd0;
            tx_bit  <= 4'd0;
            tx_sh   <= 9'h1FF;
            txd     <= 1'b1;
        end else if (!tx_busy) begin
            if (wr && addr == 2'd0) begin
                tx_busy <= 1'b1;
                txd     <= 1'b0;                 // start bit
                tx_sh   <= {1'b1, wdata[7:0]};
                tx_bit  <= 4'd0;
                tx_cnt  <= div;
            end
        end else if (tx_cnt == 13'd0) begin
            tx_cnt <= div;
            if (tx_bit == 4'd9) begin
                tx_busy <= 1'b0;                 // stop bit finished
            end else begin
                txd    <= tx_sh[0];
                tx_sh  <= {1'b1, tx_sh[8:1]};
                tx_bit <= tx_bit + 4'd1;
            end
        end else begin
            tx_cnt <= tx_cnt - 13'd1;
        end
    end

    // ---------------- receiver ----------------
    reg        rx_busy;
    reg [12:0] rx_cnt;
    reg [3:0]  rx_bit;     // 0 = start bit, 1..8 = data, 9 = stop
    reg [7:0]  rx_sh;
    reg [7:0]  rx_data;
    reg        rx_valid;
    reg        rx_overrun;

    always @(posedge clk) begin
        if (!rst_n) begin
            rx_busy    <= 1'b0;
            rx_cnt     <= 13'd0;
            rx_bit     <= 4'd0;
            rx_sh      <= 8'd0;
            rx_data    <= 8'd0;
            rx_valid   <= 1'b0;
            rx_overrun <= 1'b0;
        end else begin
            if (rd && addr == 2'd0)             rx_valid   <= 1'b0;
            if (wr && addr == 2'd1 && wdata[2]) rx_overrun <= 1'b0;

            if (!rx_busy) begin
                if (!rxd) begin                  // falling edge = start bit begins
                    rx_busy <= 1'b1;
                    rx_bit  <= 4'd0;
                    rx_cnt  <= {1'b0, div[12:1]};   // wait half a bit: sample mid-bit
                end
            end else if (rx_cnt == 13'd0) begin
                rx_cnt <= div;
                if (rx_bit == 4'd0) begin
                    if (rxd) rx_busy <= 1'b0;    // was only a glitch
                    else     rx_bit  <= 4'd1;
                end else if (rx_bit != 4'd9) begin
                    rx_sh  <= {rxd, rx_sh[7:1]};
                    rx_bit <= rx_bit + 4'd1;
                end else begin
                    rx_busy <= 1'b0;
                    if (rxd) begin               // valid stop bit
                        rx_data  <= rx_sh;
                        rx_valid <= 1'b1;
                        if (rx_valid) rx_overrun <= 1'b1;
                    end
                end
            end else begin
                rx_cnt <= rx_cnt - 13'd1;
            end
        end
    end

    always @(posedge clk) begin
        if (!rst_n)                 div <= DIV_RESET;
        else if (wr && addr == 2'd2) div <= wdata[12:0];
    end

    assign rx_valid_o = rx_valid;

    always @(*) begin
        case (addr)
            2'd0:    rdata = {24'd0, rx_data};
            2'd1:    rdata = {29'd0, rx_overrun, rx_valid, tx_busy};
            default: rdata = {19'd0, div};
        endcase
    end

endmodule
