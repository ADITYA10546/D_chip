// Unit test: dc_rc_capture (PWM mode, glitch rejection, link loss, PPM mode)
`default_nettype none
`timescale 1ns / 1ps

module tb_rc_capture;
    reg clk = 0;
    always #125 clk = ~clk;          // 4 MHz, tick_div = 3 -> real microseconds

    reg         rst_n = 0;
    wire        us_tick, ms_tick;
    reg  [4:0]  rc_raw = 0;
    reg  [4:0]  s0 = 0, rc_in = 0;
    reg  [2:0]  addr = 0;
    reg         wr = 0;
    reg  [31:0] wdata = 0;
    wire [31:0] rdata;
    wire        rc_lost;

    always @(posedge clk) begin s0 <= rc_raw; rc_in <= s0; end

    dc_timebase i_tb (.clk(clk), .rst_n(rst_n), .tick_div(7'd3), .us_tick(us_tick), .ms_tick(ms_tick));
    dc_rc_capture dut (.clk(clk), .rst_n(rst_n), .us_tick(us_tick), .ms_tick(ms_tick),
                       .rc_in(rc_in), .addr(addr), .wr(wr), .wdata(wdata), .rdata(rdata),
                       .rc_lost(rc_lost));

    integer errors = 0, checks = 0;

    task automatic check(input cond, input [255:0] what);
        begin
            checks = checks + 1;
            if (!cond) begin errors = errors + 1; $display("  FAIL: %0s  (t=%0t)", what, $time); end
        end
    endtask

    task automatic bus_write(input [2:0] a, input [31:0] d);
        begin @(negedge clk); addr = a; wdata = d; wr = 1; @(negedge clk); wr = 0; end
    endtask

    reg [31:0] rd;
    task automatic bus_read(input [2:0] a);
        begin @(negedge clk); addr = a; @(negedge clk); rd = rdata; end
    endtask

    task automatic check_ch(input [2:0] ch, input integer exp);
        begin
            bus_read(ch);
            check(($signed(rd) >= exp - 1) && ($signed(rd) <= exp + 1), "channel width");
            if (!(($signed(rd) >= exp - 1) && ($signed(rd) <= exp + 1)))
                $display("        ch%0d = %0d, expected %0d", ch, rd, exp);
        end
    endtask

    task automatic pulse(input integer ch, input integer us);
        begin rc_raw[ch] = 1; #(us * 1000); rc_raw[ch] = 0; end
    endtask

    // One PPM frame on channel 0: 400 us marker pulses, gaps set the channel values
    task automatic ppm_frame(input integer c1, input integer c2, input integer c3, input integer c4, input integer c5);
        integer v [0:7];
        integer n;
        begin
            v[0] = c1; v[1] = c2; v[2] = c3; v[3] = c4; v[4] = c5; v[5] = 1500; v[6] = 1500; v[7] = 1500;
            for (n = 0; n < 8; n = n + 1) begin
                rc_raw[0] = 1; #400_000; rc_raw[0] = 0; #((v[n] - 400) * 1000);
            end
            rc_raw[0] = 1; #400_000; rc_raw[0] = 0;      // closing edge of channel 8
            #6_000_000;                                   // sync gap
        end
    endtask

    initial begin
        $display("== tb_rc_capture ==");
        repeat (8) @(negedge clk);
        rst_n = 1;
        #50_000;

        // 1. Before any pulse the link is "lost"
        bus_read(5);
        check(rd[8] == 1, "link lost before first pulse");

        // 2. Five channels at once, different widths, random phase
        fork
            begin #13_370;  pulse(0, 1000); end
            begin #71_230;  pulse(1, 1500); end
            begin #5_550;   pulse(2, 2000); end
            begin #99_910;  pulse(3, 1234); end
            begin #42_420;  pulse(4, 1777); end
        join
        #20_000;
        check_ch(0, 1000); check_ch(1, 1500); check_ch(2, 2000); check_ch(3, 1234); check_ch(4, 1777);
        bus_read(5);
        check(rd[4:0] == 5'b11111, "fresh flags set for all channels");
        check(rd[8] == 0, "link alive after pulses");

        // 3. Fresh flags are write-1-to-clear
        bus_write(5, 32'h0000_0015);
        bus_read(5);
        check(rd[4:0] == 5'b01010, "fresh flags cleared selectively");
        bus_write(5, 32'h0000_001F);

        // 4. Implausible pulses are ignored
        pulse(0, 300);  #20_000;         // glitch
        pulse(1, 2500); #20_000;         // stuck-high-ish
        check_ch(0, 1000); check_ch(1, 1500);
        bus_read(5);
        check(rd[4:0] == 5'b00000, "glitch and over-long pulse rejected");

        // 5. Link loss after timeout
        bus_write(6, 32'h0000_1400);     // PWM mode, 20 ms timeout
        pulse(2, 1100);
        #10_000_000;
        bus_read(5); check(rd[8] == 0, "link still alive at 10 ms");
        #15_000_000;
        bus_read(5); check(rd[8] == 1, "link lost after 20 ms without pulses");
        check(rc_lost == 1, "rc_lost output high");
        pulse(2, 1100); #20_000;
        check(rc_lost == 0, "link recovers on next good pulse");

        // 6. PPM mode
        bus_write(6, 32'h0000_1401);     // PPM mode, 20 ms timeout
        bus_write(5, 32'h0000_001F);
        rc_raw = 0;
        #6_000_000;
        ppm_frame(1100, 1300, 1500, 1700, 1900);
        ppm_frame(1100, 1300, 1500, 1700, 1900);
        check_ch(0, 1100); check_ch(1, 1300); check_ch(2, 1500); check_ch(3, 1700); check_ch(4, 1900);
        bus_read(5);
        check(rd[4:0] == 5'b11111 && rd[8] == 0, "PPM: all channels fresh, link alive");
        ppm_frame(1987, 1012, 1500, 1234, 1001);
        check_ch(0, 1987); check_ch(1, 1012); check_ch(2, 1500); check_ch(3, 1234); check_ch(4, 1001);

        $display("  %0d checks, %0d errors", checks, errors);
        if (errors == 0) $display("PASS tb_rc_capture"); else $display("FAIL tb_rc_capture");
        $finish;
    end
endmodule
