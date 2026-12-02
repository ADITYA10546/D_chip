/*
 * D_chip - drone flight-controller SoC
 * dc_esc_pwm: 4-channel ESC (motor) pulse generator with a hardware safety gate.
 *
 * An ESC wants a pulse 1000..2000 us wide, repeated every frame
 * (2500 us = 400 Hz by default, which SimonK ESCs accept).
 *
 *   cnt :  0 ............ period-1, 0 ............
 *   esc :  ____|~~~~~~~~|__________|~~~~~~|______      high while cnt < width
 *
 * Safety rules built into the hardware (firmware cannot override them):
 *   - after reset the pins are silent (no pulses) until firmware sets OUT_EN
 *   - the ARM bit can only be set while the watchdog is running and healthy
 *   - when `kill` is asserted the ARM bit is cleared and every motor gets the
 *     SAFE pulse (1000 us = motor stopped) instead of its commanded width
 *   - new widths are taken at a frame boundary, so a pulse never changes
 *     width half-way through
 *
 * Register map (word index = addr):
 *   0 CTRL    RW  [0] OUT_EN  [1] ARM            R: [4] kill  [5] armed
 *   1 FLAGS   R   [0] frame flag (set at every frame start)   W: write 1 to clear
 *   2 PERIOD  RW  [14:0] frame length in us (reset 2500)
 *   3 SAFE    RW  [10:0] pulse sent when not armed, us (reset 1000)
 *   4..7 DUTY0..3 RW [10:0] commanded pulse width in us (reset 1000)
 *
 * Copyright (c) 2026 Aditya Vardhan
 * SPDX-License-Identifier: Apache-2.0
 */
`default_nettype none

module dc_esc_pwm (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        us_tick,

    // register bus
    input  wire [2:0]  addr,
    input  wire        wr,
    input  wire [31:0] wdata,
    output reg  [31:0] rdata,

    // safety inputs from dc_failsafe
    input  wire        kill,          // force SAFE pulse on all motors, drop ARM
    input  wire        arm_allowed,   // watchdog running and not tripped

    output wire [3:0]  esc,           // ESC signal pins
    output reg         frame_start,   // 1-clock pulse at the start of every frame
    output wire        armed
);

    reg        out_en;
    reg        arm;
    reg        frame_flag;
    reg [14:0] period;
    reg [10:0] safe;
    reg [10:0] duty0, duty1, duty2, duty3;   // written by firmware
    reg [10:0] act0,  act1,  act2,  act3;    // latched copies used for the running frame
    reg [14:0] cnt;

    assign armed = arm & out_en & ~kill;

    wire [14:0] cnt_next = cnt + 15'd1;
    wire        wrap     = us_tick && (cnt_next >= period);

    always @(posedge clk) begin
        if (!rst_n) begin
            out_en      <= 1'b0;
            arm         <= 1'b0;
            frame_flag  <= 1'b0;
            period      <= 15'd2500;
            safe        <= 11'd1000;
            duty0       <= 11'd1000;
            duty1       <= 11'd1000;
            duty2       <= 11'd1000;
            duty3       <= 11'd1000;
            act0        <= 11'd1000;
            act1        <= 11'd1000;
            act2        <= 11'd1000;
            act3        <= 11'd1000;
            cnt         <= 15'd0;
            frame_start <= 1'b0;
        end else begin
            // ---- frame counter ----
            frame_start <= wrap;
            if (us_tick) cnt <= wrap ? 15'd0 : cnt_next;

            // ---- take the new widths only at a frame boundary ----
            if (wrap) begin
                act0 <= duty0;
                act1 <= duty1;
                act2 <= duty2;
                act3 <= duty3;
                frame_flag <= 1'b1;
            end

            // ---- register writes ----
            if (wr) begin
                case (addr)
                    3'd0: begin
                        out_en <= wdata[0];
                        arm    <= wdata[1] & wdata[0] & arm_allowed & ~kill;
                    end
                    3'd1: if (wdata[0] && !wrap) frame_flag <= 1'b0;
                    3'd2: period <= wdata[14:0];
                    3'd3: safe   <= wdata[10:0];
                    3'd4: duty0  <= wdata[10:0];
                    3'd5: duty1  <= wdata[10:0];
                    3'd6: duty2  <= wdata[10:0];
                    3'd7: duty3  <= wdata[10:0];
                endcase
            end

            // ---- hardware safety: losing permission always drops ARM ----
            if (kill || !arm_allowed) arm <= 1'b0;
        end
    end

    // Not armed -> every motor gets the SAFE width, immediately.
    wire [10:0] w0 = armed ? act0 : safe;
    wire [10:0] w1 = armed ? act1 : safe;
    wire [10:0] w2 = armed ? act2 : safe;
    wire [10:0] w3 = armed ? act3 : safe;

    // Pulses longer than 2047 us are impossible: cnt[14:11] must be zero.
    wire in_range = (cnt[14:11] == 4'd0);

    // Registered outputs: a comparator output can glitch while the counter
    // bits settle, and an ESC must never see a glitch. One flip-flop per pin
    // makes the pulses clean (at the cost of one clock = 16 ns of delay).
    reg [3:0] esc_r;
    always @(posedge clk) begin
        if (!rst_n) esc_r <= 4'b0000;
        else begin
            esc_r[0] <= out_en & in_range & (cnt[10:0] < w0);
            esc_r[1] <= out_en & in_range & (cnt[10:0] < w1);
            esc_r[2] <= out_en & in_range & (cnt[10:0] < w2);
            esc_r[3] <= out_en & in_range & (cnt[10:0] < w3);
        end
    end
    assign esc = esc_r;

    always @(*) begin
        case (addr)
            3'd0: rdata = {26'd0, armed, kill, 2'b00, arm, out_en};
            3'd1: rdata = {31'd0, frame_flag};
            3'd2: rdata = {17'd0, period};
            3'd3: rdata = {21'd0, safe};
            3'd4: rdata = {21'd0, duty0};
            3'd5: rdata = {21'd0, duty1};
            3'd6: rdata = {21'd0, duty2};
            default: rdata = {21'd0, duty3};
        endcase
    end

endmodule
