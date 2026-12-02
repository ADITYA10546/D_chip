/*
 * D_chip - drone flight-controller SoC
 * dc_failsafe: watchdog + kill logic. This block decides whether the motors
 *              are allowed to spin. It is deliberately tiny and independent
 *              of the CPU: if the firmware hangs, the motors still stop.
 *
 *   firmware writes 0xA5 to KICK every control loop  -> counter back to 0
 *   no kick for TIMEOUT milliseconds                 -> TRIPPED (sticky)
 *   TRIPPED                                          -> kill = 1, ARM dropped
 *
 * A trip can only be cleared by writing 0x5A, which also stops the watchdog,
 * so the firmware has to kick again and re-arm on purpose.
 *
 * Optional: RC_KILL_EN makes loss of the radio link a hardware kill too.
 * (Default off - the firmware gets rc_lost and can descend gently instead.)
 *
 * Register map (word index = addr):
 *   0 KICK/STATUS  W: 0xA5 kick, 0x5A clear trip
 *                  R: [0] running [1] tripped [2] rc_lost [3] kill [15:8] ms since last kick
 *   1 CFG          RW [7:0] timeout in ms (reset 50)   [8] RC_KILL_EN (reset 0)
 *
 * Copyright (c) 2026 Aditya Vardhan
 * SPDX-License-Identifier: Apache-2.0
 */
`default_nettype none

module dc_failsafe (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        ms_tick,

    input  wire        addr,
    input  wire        wr,
    input  wire [31:0] wdata,
    output wire [31:0] rdata,

    input  wire        rc_lost,       // from dc_rc_capture
    output wire        kill,          // to dc_esc_pwm
    output wire        arm_allowed    // to dc_esc_pwm
);

    reg       running;
    reg       tripped;
    reg [7:0] cnt;
    reg [7:0] timeout;
    reg       rc_kill_en;

    wire kick  = wr && !addr && (wdata[7:0] == 8'hA5);
    wire clear = wr && !addr && (wdata[7:0] == 8'h5A);

    always @(posedge clk) begin
        if (!rst_n) begin
            running    <= 1'b0;
            tripped    <= 1'b0;
            cnt        <= 8'd0;
            timeout    <= 8'd50;
            rc_kill_en <= 1'b0;
        end else begin
            if (clear) begin
                tripped <= 1'b0;
                running <= 1'b0;
                cnt     <= 8'd0;
            end else if (kick && !tripped) begin
                running <= 1'b1;
                cnt     <= 8'd0;
            end else if (ms_tick && running && !tripped) begin
                if (cnt >= timeout) tripped <= 1'b1;
                else                cnt     <= cnt + 8'd1;
            end

            if (wr && addr) begin
                timeout    <= wdata[7:0];
                rc_kill_en <= wdata[8];
            end
        end
    end

    wire rc_kill = rc_kill_en & rc_lost;

    assign kill        = tripped | rc_kill;
    assign arm_allowed = running & ~tripped & ~rc_kill;

    assign rdata = addr ? {23'd0, rc_kill_en, timeout}
                        : {16'd0, cnt, 4'd0, kill, rc_lost, tripped, running};

endmodule
