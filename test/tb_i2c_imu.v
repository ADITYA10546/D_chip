// Unit test: dc_i2c_imu against the MPU6050 bus model
`default_nettype none
`timescale 1ns / 1ps

module tb_i2c_imu;
    reg clk = 0;
    always #125 clk = ~clk;          // 4 MHz

    reg         rst_n = 0;
    reg  [3:0]  addr = 0;
    reg         wr = 0;
    reg  [31:0] wdata = 0;
    wire [31:0] rdata;
    reg         trig = 0;
    wire        scl, sda_o, done;
    wire        sda_slave;

    // open-drain bus: low if anybody pulls low
    wire sda = sda_o & sda_slave;
    reg  s0 = 1, sda_i = 1;
    always @(posedge clk) begin s0 <= sda; sda_i <= s0; end

    reg signed [15:0] ax = 0, ay = 0, az = 0, temp = 0, gx = 0, gy = 0, gz = 0;

    dc_i2c_imu dut (.clk(clk), .rst_n(rst_n), .addr(addr), .wr(wr), .wdata(wdata), .rdata(rdata),
                    .trig(trig), .scl_o(scl), .sda_o(sda_o), .sda_i(sda_i), .done_o(done));

    mpu6050_model imu (.scl(scl), .sda(sda), .sda_drive(sda_slave),
                       .ax(ax), .ay(ay), .az(az), .temp(temp), .gx(gx), .gy(gy), .gz(gz));

    integer errors = 0, checks = 0;

    task automatic check(input cond, input [255:0] what);
        begin
            checks = checks + 1;
            if (!cond) begin errors = errors + 1; $display("  FAIL: %0s  (t=%0t)", what, $time); end
        end
    endtask

    task automatic bus_write(input [3:0] a, input [31:0] d);
        begin @(negedge clk); addr = a; wdata = d; wr = 1; @(negedge clk); wr = 0; end
    endtask

    reg [31:0] rd;
    task automatic bus_read(input [3:0] a);
        begin @(negedge clk); addr = a; @(negedge clk); rd = rdata; end
    endtask

    task automatic wait_done;
        integer guard;
        begin
            guard = 0;
            while (!done && guard < 200000) begin @(negedge clk); guard = guard + 1; end
            check(done, "transaction finished");
        end
    endtask

    task automatic check_word(input [3:0] a, input signed [15:0] exp);
        begin
            bus_read(a);
            check($signed(rd) == exp, "sensor word");
            if ($signed(rd) != exp) $display("        word %0d = %0d, expected %0d", a - 4, $signed(rd), exp);
        end
    endtask

    task automatic pulse_trig;
        begin @(negedge clk); trig = 1; @(negedge clk); trig = 0; end
    endtask

    // SCL period measurement + "SDA only moves while SCL is low" is checked by the model
    realtime t_scl = 0;
    real     scl_period = 0;
    always @(posedge scl) begin scl_period = ($realtime - t_scl); t_scl = $realtime; end

    localparam [31:0] CMD_READ14 = 32'h0D00_3BE8;   // len-1=13, reg 0x3B, read, dev 0x68

    initial begin
        $display("== tb_i2c_imu ==");
        repeat (8) @(negedge clk);
        rst_n = 1;
        bus_write(1, 32'd1);             // quarter bit = 2 clocks -> SCL period 2 us
        check(scl === 1'b1 && sda === 1'b1, "bus idle high after reset");

        // 1. Register write: wake the sensor (PWR_MGMT_1 = 0)
        check(imu.regs[8'h6B] == 8'h40, "model starts asleep");
        bus_write(0, {8'h00, 8'h00, 8'h6B, 8'h68});
        wait_done;
        bus_read(0);
        check(rd[3:0] == 4'b0010, "write: done, no nack");
        check(imu.regs[8'h6B] == 8'h00, "write landed in sensor register");
        check(scl_period > 1999.0 && scl_period < 2001.0, "SCL period = 8 clocks at div=1");
        bus_write(2, 32'h2);

        // 2. Single register read: WHO_AM_I
        bus_write(0, {8'h00, 8'h00, 8'h75, 8'hE8});
        wait_done;
        bus_read(4);
        check(rd[15:8] == 8'h68, "WHO_AM_I reads 0x68");
        bus_write(2, 32'h2);

        // 3. 14-byte burst with awkward values (sign extension, byte order)
        ax = 16'sd4096; ay = -16'sd1234; az = 16'sh7FFF; temp = -16'sd32768;
        gx = 16'sd1;    gy = -16'sd1;    gz = 16'sh1234;
        bus_write(0, CMD_READ14);
        wait_done;
        check_word(4, 16'sd4096);  check_word(5, -16'sd1234); check_word(6, 16'sh7FFF);
        check_word(7, -16'sd32768); check_word(8, 16'sd1);    check_word(9, -16'sd1);
        check_word(10, 16'sh1234);
        check(imu.bytes_read == 15, "sensor sent exactly 14 burst bytes (+1 WHO_AM_I)");
        bus_write(2, 32'h2);

        // 4. Nobody at this address -> NACK reported, bus released
        bus_write(0, {8'h00, 8'h00, 8'h75, 8'hE9});
        wait_done;
        bus_read(0);
        check(rd[2] == 1 && rd[0] == 0, "wrong address gives nack");
        check(scl === 1'b1 && sda === 1'b1, "bus released after nack");
        bus_write(2, 32'hE);

        // 5. AUTO mode: every trigger produces one fresh, consistent sample
        ax = 100; ay = 200; az = 300; temp = 400; gx = 500; gy = 600; gz = 700;
        bus_write(0, CMD_READ14 | 32'h8000_0000);
        wait_done;
        check_word(4, 100); check_word(10, 700);
        bus_write(2, 32'h2);

        ax = -100; gz = -700;
        pulse_trig; #2000; wait_done;
        check_word(4, -100); check_word(10, -700);
        bus_write(2, 32'h2);

        ax = 31000; gz = -31000;
        pulse_trig; #2000; wait_done;
        check_word(4, 31000); check_word(10, -31000);
        bus_read(0);
        check(rd[3] == 0 && rd[8] == 1, "auto mode on, no overrun so far");

        // 6. Firmware too slow: trigger while the last sample is uncollected -> overrun flag
        pulse_trig; #2000;
        bus_read(0);
        check(rd[3] == 1, "overrun flagged when a sample is not collected");
        wait_done;
        bus_write(2, 32'hE);

        // 7. Stop AUTO: triggers are ignored
        bus_write(2, 32'h100);
        pulse_trig; #20_000;
        bus_read(0);
        check(rd[0] == 0 && rd[8] == 0 && rd[1] == 0, "auto stopped: trigger ignored");

        // 8. Protocol cleanliness, judged by the slave
        check(imu.protocol_errors == 0, "no START/STOP in the middle of a byte");
        check(imu.starts == 2 * imu.stops - 2 || imu.starts > imu.stops, "starts/stops plausible");
        $display("  bus statistics: %0d starts, %0d stops, %0d bytes written, %0d bytes read",
                 imu.starts, imu.stops, imu.bytes_written, imu.bytes_read);

        $display("  %0d checks, %0d errors", checks, errors);
        if (errors == 0) $display("PASS tb_i2c_imu"); else $display("FAIL tb_i2c_imu");
        $finish;
    end
endmodule
