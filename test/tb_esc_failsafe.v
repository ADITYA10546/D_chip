// Unit test: dc_esc_pwm + dc_failsafe + dc_timebase
// Checks pulse widths, frame period, glitch-free updates and every safety rule.
`default_nettype none
`timescale 1ns / 1ps

module tb_esc_failsafe;
    reg clk = 0;
    always #125 clk = ~clk;          // 4 MHz, tick_div = 3 -> real microseconds

    reg         rst_n = 0;
    wire        us_tick, ms_tick;
    reg  [2:0]  e_addr = 0;
    reg         e_wr = 0;
    reg  [31:0] e_wdata = 0;
    wire [31:0] e_rdata;
    reg         f_addr = 0;
    reg         f_wr = 0;
    reg  [31:0] f_wdata = 0;
    wire [31:0] f_rdata;
    reg         rc_lost = 0;
    wire        kill, arm_allowed, frame_start, armed;
    wire [3:0]  esc;

    dc_timebase i_tb (.clk(clk), .rst_n(rst_n), .tick_div(7'd3), .us_tick(us_tick), .ms_tick(ms_tick));
    dc_esc_pwm i_esc (.clk(clk), .rst_n(rst_n), .us_tick(us_tick),
                      .addr(e_addr), .wr(e_wr), .wdata(e_wdata), .rdata(e_rdata),
                      .kill(kill), .arm_allowed(arm_allowed),
                      .esc(esc), .frame_start(frame_start), .armed(armed));
    dc_failsafe i_fs (.clk(clk), .rst_n(rst_n), .ms_tick(ms_tick),
                      .addr(f_addr), .wr(f_wr), .wdata(f_wdata), .rdata(f_rdata),
                      .rc_lost(rc_lost), .kill(kill), .arm_allowed(arm_allowed));

    integer errors = 0;
    integer checks = 0;

    task automatic esc_write(input [2:0] a, input [31:0] d);
        begin @(negedge clk); e_addr = a; e_wdata = d; e_wr = 1; @(negedge clk); e_wr = 0; end
    endtask
    task automatic fs_write(input a, input [31:0] d);
        begin @(negedge clk); f_addr = a; f_wdata = d; f_wr = 1; @(negedge clk); f_wr = 0; end
    endtask

    // ---- measure every pulse on every channel ----
    realtime t_rise [0:3];
    real     width  [0:3];     // us
    real     period [0:3];     // us
    integer  edges  [0:3];
    integer  bad_width = 0;    // any pulse that is neither the old nor the new value
    integer  allow_a = 1000, allow_b = 1000;
    genvar g;
    generate
        for (g = 0; g < 4; g = g + 1) begin : g_meas
            initial begin t_rise[g] = 0; width[g] = 0; period[g] = 0; edges[g] = 0; end
            always @(posedge esc[g]) begin
                period[g] = ($realtime - t_rise[g]) / 1000.0;
                t_rise[g] = $realtime;
                edges[g]  = edges[g] + 1;
            end
            always @(negedge esc[g]) width[g] = ($realtime - t_rise[g]) / 1000.0;
        end
    endgenerate
    // channel 0 watchdog for half-updated pulses
    always @(negedge esc[0]) if (rst_n) begin
        if (!(near(width[0], allow_a) || near(width[0], allow_b))) bad_width = bad_width + 1;
    end

    function automatic near(input real v, input integer exp);
        near = (v > exp - 0.6) && (v < exp + 0.6);
    endfunction

    task automatic check(input cond, input [255:0] what);
        begin
            checks = checks + 1;
            if (!cond) begin errors = errors + 1; $display("  FAIL: %0s  (t=%0t)", what, $time); end
        end
    endtask

    task automatic check_widths(input integer w0, input integer w1, input integer w2, input integer w3, input [255:0] what);
        begin
            check(near(width[0], w0) && near(width[1], w1) && near(width[2], w2) && near(width[3], w3), what);
            if (!(near(width[0], w0) && near(width[1], w1) && near(width[2], w2) && near(width[3], w3)))
                $display("        got %0.1f %0.1f %0.1f %0.1f, expected %0d %0d %0d %0d",
                         width[0], width[1], width[2], width[3], w0, w1, w2, w3);
        end
    endtask

    // ---- background watchdog kicker (what the firmware does every loop) ----
    reg kicking = 0;
    always begin
        #1_000_000;                         // every 1 ms
        if (kicking) fs_write(0, 32'hA5);
    end

    integer e0;
    initial begin
        $display("== tb_esc_failsafe ==");
        repeat (8) @(negedge clk);
        rst_n = 1;

        // 1. After reset: pins silent
        #6_000_000;
        check(edges[0] == 0 && edges[1] == 0 && edges[2] == 0 && edges[3] == 0, "pins silent after reset");

        // 2. OUT_EN only: SAFE pulse (1000 us) at 400 Hz
        esc_write(0, 32'h1);
        #8_000_000;
        check_widths(1000, 1000, 1000, 1000, "OUT_EN gives 1000us safe pulses");
        check(near(period[0], 2500) && near(period[3], 2500), "frame period 2500us");

        // 3. ARM without a running watchdog must be refused
        esc_write(4, 1200); esc_write(5, 1400); esc_write(6, 1600); esc_write(7, 1800);
        esc_write(0, 32'h3);
        @(negedge clk); e_addr = 0;
        @(negedge clk);
        check(e_rdata[1] == 0 && e_rdata[5] == 0, "ARM refused without watchdog");
        #6_000_000;
        check_widths(1000, 1000, 1000, 1000, "still safe pulses when not armed");

        // 4. Kick watchdog, arm: commanded widths appear
        fs_write(1, 32'd5);                 // 5 ms timeout
        kicking = 1;
        #1_500_000;
        allow_a = 1000; allow_b = 1200;
        esc_write(0, 32'h3);
        @(negedge clk); e_addr = 0; @(negedge clk);
        check(e_rdata[5] == 1, "armed with watchdog running");
        #8_000_000;
        check_widths(1200, 1400, 1600, 1800, "armed: commanded widths on all four motors");

        // 5. Width change mid-frame never produces a half-updated pulse
        allow_a = 1200; allow_b = 1900;
        e0 = bad_width;
        @(posedge esc[0]); #600_000;        // 600 us into a pulse
        esc_write(4, 1900);
        #8_000_000;
        check_widths(1900, 1400, 1600, 1800, "duty0 updated to 1900");
        check(bad_width == e0, "no half-updated pulse (only old or new width seen)");

        // 6. Firmware hangs (stops kicking): watchdog trips, motors forced safe
        allow_a = 1900; allow_b = 1000;
        kicking = 0;
        #12_000_000;
        @(negedge clk); f_addr = 0; @(negedge clk);
        check(f_rdata[1] == 1 && f_rdata[3] == 1, "watchdog tripped -> kill");
        check_widths(1000, 1000, 1000, 1000, "kill forces 1000us on all motors");
        @(negedge clk); e_addr = 0; @(negedge clk);
        check(e_rdata[1] == 0, "ARM bit dropped by kill");

        // 7. Cannot re-arm while tripped, even if kicking again
        kicking = 1;
        #2_000_000;
        esc_write(0, 32'h3);
        @(negedge clk); e_addr = 0; @(negedge clk);
        check(e_rdata[5] == 0, "re-arm refused while tripped");

        // 8. Clear trip -> must kick again before arming
        kicking = 0;
        #1_500_000;
        fs_write(0, 32'h5A);
        esc_write(0, 32'h3);
        @(negedge clk); e_addr = 0; @(negedge clk);
        check(e_rdata[5] == 0, "re-arm refused after clear until kicked");
        kicking = 1;
        #1_500_000;
        allow_a = 1000; allow_b = 1900;
        esc_write(0, 32'h3);
        #8_000_000;
        check_widths(1900, 1400, 1600, 1800, "re-armed after clear + kick");

        // 9. Optional RC-loss hard kill
        fs_write(1, 32'h105);               // RC_KILL_EN, timeout 5
        rc_lost = 1;
        #6_000_000;
        check_widths(1000, 1000, 1000, 1000, "RC loss kill forces safe pulses");
        rc_lost = 0;
        #6_000_000;
        check_widths(1000, 1000, 1000, 1000, "motors stay stopped after link returns (needs re-arm)");

        // 10. 50 Hz mode
        esc_write(2, 32'd20000);
        #65_000_000;
        check(near(period[0], 20000), "frame period 20000us (50 Hz)");

        // 11. OUT_EN = 0 silences the pins
        esc_write(0, 32'h0);
        #1_000_000;
        e0 = edges[0];
        #45_000_000;
        check(edges[0] == e0 && esc == 4'b0000, "OUT_EN=0 silences pins");

        $display("  %0d checks, %0d errors", checks, errors);
        if (errors == 0) $display("PASS tb_esc_failsafe"); else $display("FAIL tb_esc_failsafe");
        $finish;
    end
endmodule
