/*
 * D_chip - drone flight-controller SoC
 * dc_timebase: turns the system clock into the two time units the rest of
 *              the chip thinks in: 1 microsecond and 1 millisecond.
 *
 * Copyright (c) 2026 Aditya Vardhan
 * SPDX-License-Identifier: Apache-2.0
 */
`default_nettype none

module dc_timebase (
    input  wire       clk,
    input  wire       rst_n,
    input  wire [6:0] tick_div,   // clock cycles per microsecond, minus 1 (63 for 64 MHz)
    output reg        us_tick,    // high for 1 clock, once per microsecond
    output reg        ms_tick     // high for 1 clock, once per millisecond
);

    reg [6:0] div_cnt;   // counts clock cycles inside one microsecond
    reg [9:0] us_cnt;    // counts microseconds inside one millisecond

    wire div_wrap = (div_cnt >= tick_div);

    always @(posedge clk) begin
        if (!rst_n) begin
            div_cnt <= 7'd0;
            us_cnt  <= 10'd0;
            us_tick <= 1'b0;
            ms_tick <= 1'b0;
        end else begin
            div_cnt <= div_wrap ? 7'd0 : div_cnt + 7'd1;
            us_tick <= div_wrap;

            ms_tick <= 1'b0;
            if (us_tick) begin
                if (us_cnt == 10'd999) begin
                    us_cnt  <= 10'd0;
                    ms_tick <= 1'b1;
                end else begin
                    us_cnt <= us_cnt + 10'd1;
                end
            end
        end
    end

endmodule
