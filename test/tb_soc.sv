// Full-chip test: the real firmware binary runs on the real RTL, flying a
// simulated quadcopter.
//
//   D_chip (RTL) <-> QSPI flash/RAM model (firmware image)
//                <-> MPU6050 model  <- quadcopter physics <- measured ESC pulses
//                <-  RC receiver model (5 PWM channels)
//                <-> UART monitor / command sender
//
// Physics is a deliberately simple rigid body (three decoupled axes, linear
// thrust, first-order motor lag). It is good enough to prove the loop is
// wired with the right signs, is stable and rejects disturbances - it is not
// a substitute for tuning on the real airframe.
//
// SPDX-License-Identifier: Apache-2.0
`default_nettype none
`timescale 1ns / 1ps

module tb_soc;

`ifndef FW_HEX
`define FW_HEX "fw/dchip_fw_sim.hex"
`endif

    // ------------------------------------------------------------------
    // Clock, reset, chip
    // ------------------------------------------------------------------
    reg clk = 0;
    always #7.8125 clk = ~clk;                // 64 MHz

    reg        rst_n = 1;
    wire [7:0] ui_in;
    wire [7:0] uo_out;
    wire [7:0] uio_in;
    wire [7:0] uio_out;
    wire [7:0] uio_oe;

    tt_um_aditya_dchip dut (
        .ui_in(ui_in), .uo_out(uo_out),
        .uio_in(uio_in), .uio_out(uio_out), .uio_oe(uio_oe),
        .ena(1'b1), .clk(clk), .rst_n(rst_n)
    );

    wire       uart_tx = uo_out[0];
    wire [3:0] esc     = uo_out[4:1];
    wire       scl     = uo_out[5];
    wire       sda_o   = uo_out[6];
    wire       led     = uo_out[7];

    // ------------------------------------------------------------------
    // QSPI flash + RAM
    // ------------------------------------------------------------------
    reg        flash_fault = 0;               // 1 = flash returns garbage (CPU crash)
    wire [3:0] qspi_from_mem;
    wire [3:0] qspi_data_out = {uio_out[5:4], uio_out[2:1]};
    wire [3:0] qspi_data_oe  = {uio_oe[5:4],  uio_oe[2:1]};
    wire [3:0] qspi_to_chip  = !rst_n ? 4'b0001                     // read latency = 1
                             : flash_fault ? 4'b0000 : qspi_from_mem;

    assign uio_in = {2'b00, qspi_to_chip[3:2], 1'b0, qspi_to_chip[1:0], 1'b0};

    sim_qspi_pmod #(.ROM_BITS(16), .RAM_BITS(13), .INIT_FILE(`FW_HEX)) i_mem (
        .qspi_data_in(qspi_data_out & qspi_data_oe),
        .qspi_data_out(qspi_from_mem),
        .qspi_clk(uio_out[3]),
        .qspi_flash_select(uio_out[0]),
        .qspi_ram_a_select(uio_out[6]),
        .qspi_ram_b_select(uio_out[7]),
        .debug_clk(1'b0), .debug_addr(25'd0), .debug_data()
    );

    // ------------------------------------------------------------------
    // MPU6050 on the I2C bus
    // ------------------------------------------------------------------
    reg  imu_fault = 0;                       // 1 = sensor unplugged
    wire sda_slave;
    wire sda = sda_o & (sda_slave | imu_fault);
    reg signed [15:0] s_ax = 0, s_ay = 0, s_az = 16'sd4096, s_gx = 0, s_gy = 0, s_gz = 0;

    mpu6050_model i_imu (
        .scl(scl), .sda(sda), .sda_drive(sda_slave),
        .ax(s_ax), .ay(s_ay), .az(s_az), .temp(16'sd0), .gx(s_gx), .gy(s_gy), .gz(s_gz)
    );

    // ------------------------------------------------------------------
    // RC receiver: 5 PWM channels, 50 Hz, one after another
    // ------------------------------------------------------------------
    reg       rc_en = 1;
    reg [4:0] rc = 0;
    integer   rc_w [0:4];
    integer   rc_i;
    initial begin
        rc_w[0] = 1500; rc_w[1] = 1500; rc_w[2] = 1000; rc_w[3] = 1500; rc_w[4] = 1000;
        #3_000_000;
        forever begin
            if (rc_en) begin
                for (rc_i = 0; rc_i < 5; rc_i = rc_i + 1) begin
                    rc[rc_i] = 1; #(rc_w[rc_i] * 1000); rc[rc_i] = 0; #100_000;
                end
                #10_000_000;
            end else begin
                #1_000_000;
            end
        end
    end

    // ------------------------------------------------------------------
    // UART: monitor chip -> host, and a host -> chip sender
    // ------------------------------------------------------------------
    localparam real BIT_NS = 556 * 15.625;    // 115108 baud, what the chip really sends
    reg uart_rx = 1;

    string  line = "";
    integer n_lines = 0;
    integer seen_ready = 0, seen_arm = 0, seen_disarm = 0, seen_failsafe = 0, seen_imu_fault = 0;
    integer seen_hw_kill = 0, seen_ok = 0, seen_gains = 0, seen_fault = 0, seen_imu_id = 0;
    integer t_mode = -1, t_roll = 0, t_pitch = 0, t_m1 = 0, t_m2 = 0, t_m3 = 0, t_m4 = 0;
    integer n_telemetry = 0;
    reg [7:0] ch;
    integer   ub;
    integer   quiet = 0;

    always @(negedge uart_tx) begin
        #(BIT_NS * 1.5);
        for (ub = 0; ub < 8; ub = ub + 1) begin ch[ub] = uart_tx; #(BIT_NS); end
        // now in the middle of the stop bit
        if (ch == 8'h0A) begin
            n_lines = n_lines + 1;
            if (line.len() > 0 && line[0] == "T" &&
                $sscanf(line, "T%d %h %h %h %h %h %h", t_mode, t_roll, t_pitch, t_m1, t_m2, t_m3, t_m4) == 7) begin
                n_telemetry = n_telemetry + 1;
            end else begin
                if (!quiet) $display("[%8.3f ms] uart: %s", $realtime / 1.0e6, line);
                if (line == "ready")     seen_ready     = seen_ready + 1;
                if (line == "ARM")       seen_arm       = seen_arm + 1;
                if (line == "DISARM")    seen_disarm    = seen_disarm + 1;
                if (line == "FAILSAFE")  seen_failsafe  = seen_failsafe + 1;
                if (line == "IMU FAULT") seen_imu_fault = seen_imu_fault + 1;
                if (line == "HW KILL")   seen_hw_kill   = seen_hw_kill + 1;
                if (line == "ok")        seen_ok        = seen_ok + 1;
                if (line == "imu id 68") seen_imu_id    = seen_imu_id + 1;
                if (line.len() >= 5 && line.substr(0, 4) == "gains") seen_gains = seen_gains + 1;
                if (line.len() >= 5 && line.substr(0, 4) == "FAULT") seen_fault = seen_fault + 1;
            end
            line = "";
        end else begin
            line = {line, string'(ch)};
        end
    end

    task automatic uart_send(input string s);
        integer k, b;
        reg [7:0] c;
        begin
            for (k = 0; k < s.len(); k = k + 1) begin
                c = s[k];
                uart_rx = 0; #(BIT_NS);
                for (b = 0; b < 8; b = b + 1) begin uart_rx = c[b]; #(BIT_NS); end
                uart_rx = 1; #(BIT_NS * 2);
            end
        end
    endtask

    assign ui_in = {uart_rx, 1'b0, sda, rc};

    // ------------------------------------------------------------------
    // Measure the ESC pulses the chip produces
    // ------------------------------------------------------------------
    real     cmd [0:3];                       // last pulse width per motor, us
    realtime t_rise [0:3];
    integer  n_pulse [0:3];
    genvar g;
    generate
        for (g = 0; g < 4; g = g + 1) begin : g_esc
            initial begin cmd[g] = 0.0; t_rise[g] = 0; n_pulse[g] = 0; end
            always @(posedge esc[g]) t_rise[g] = $realtime;
            always @(negedge esc[g]) begin
                cmd[g] = ($realtime - t_rise[g]) / 1000.0;
                n_pulse[g] = n_pulse[g] + 1;
            end
        end
    endgenerate

    // ------------------------------------------------------------------
    // Quadcopter physics (F450-class numbers)
    // ------------------------------------------------------------------
    localparam real PI      = 3.14159265358979;
    localparam real RAD2DEG = 180.0 / PI;
    localparam real DT      = 250.0e-6;       // integration step
    localparam real KT      = 0.00588;        // N of thrust per us above 1000 (hover near 1500 us at 1.2 kg)
    localparam real TAU_M   = 0.050;          // motor + prop time constant, s
    localparam real ARM     = 0.159;          // lever arm of a motor about the roll/pitch axis, m
    localparam real KQ      = 0.016;          // prop torque per N of thrust, m
    localparam real IXX     = 0.011;          // kg m^2
    localparam real IYY     = 0.011;
    localparam real IZZ     = 0.021;
    localparam real TAU_S   = 0.0038;         // sensor low-pass (42 Hz)
    localparam real GYRO_LSB = 65.5;          // LSB per deg/s at +-500 deg/s

    real f [0:3];                             // thrust per motor, N
    real phi = 0.0, theta = 0.0, psi = 0.0;   // rad: roll(right down+), pitch(nose down+), yaw(left+)
    real p = 0.0, q = 0.0, r = 0.0;           // rad/s
    real p_f = 0.0, q_f = 0.0, r_f = 0.0;     // low-passed, what the gyro reports
    real dist_roll = 0.0;                     // external torque, N m
    real gyro_bias [0:2];
    real target, pd, qd, rd;
    integer pi_i, noise;
    reg  physics_on = 1;

    function automatic integer sat16(input real v);
        if (v > 32767.0) sat16 = 32767;
        else if (v < -32768.0) sat16 = -32768;
        else sat16 = $rtoi(v + (v >= 0 ? 0.5 : -0.5));
    endfunction

    initial begin
        f[0] = 0; f[1] = 0; f[2] = 0; f[3] = 0;
        gyro_bias[0] = 21.0; gyro_bias[1] = -14.0; gyro_bias[2] = 9.0;
    end

    always #250_000 if (physics_on) begin
        for (pi_i = 0; pi_i < 4; pi_i = pi_i + 1) begin
            target = (cmd[pi_i] > 1000.0) ? KT * (cmd[pi_i] - 1000.0) : 0.0;
            f[pi_i] = f[pi_i] + (target - f[pi_i]) * DT / TAU_M;
        end
        pd = ((f[2] + f[3]) - (f[0] + f[1])) * ARM / IXX + dist_roll / IXX;
        qd = ((f[1] + f[2]) - (f[0] + f[3])) * ARM / IYY;
        rd = ((f[1] + f[3]) - (f[0] + f[2])) * KQ  / IZZ;
        p = p + pd * DT;  q = q + qd * DT;  r = r + rd * DT;
        phi = phi + p * DT;  theta = theta + q * DT;  psi = psi + r * DT;

        p_f = p_f + (p - p_f) * DT / TAU_S;
        q_f = q_f + (q - q_f) * DT / TAU_S;
        r_f = r_f + (r - r_f) * DT / TAU_S;

        noise = $random;
        s_gx = sat16(p_f * RAD2DEG * GYRO_LSB + gyro_bias[0] + (noise % 4));
        s_gy = sat16(q_f * RAD2DEG * GYRO_LSB + gyro_bias[1] + ((noise >>> 8) % 4));
        s_gz = sat16(r_f * RAD2DEG * GYRO_LSB + gyro_bias[2] + ((noise >>> 16) % 4));
        s_ax = sat16(-4096.0 * $sin(theta) + ((noise >>> 4) % 8));
        s_ay = sat16( 4096.0 * $sin(phi) * $cos(theta) + ((noise >>> 12) % 8));
        s_az = sat16( 4096.0 * $cos(phi) * $cos(theta) + ((noise >>> 20) % 8));
    end

    function automatic real roll_deg;   roll_deg  = phi * RAD2DEG;   endfunction
    function automatic real pitch_deg;  pitch_deg = theta * RAD2DEG; endfunction
    function automatic real absr(input real v); absr = v < 0 ? -v : v; endfunction

    // ------------------------------------------------------------------
    // Timing of the control loop, seen from outside the CPU
    // ------------------------------------------------------------------
    realtime t_frame = 0;
    real     worst_compute_us = 0.0;
    integer  n_frames = 0;
    always @(posedge clk) begin
        if (dut.frame_start) begin t_frame = $realtime; n_frames = n_frames + 1; end
        // the last thing the control loop does is write DUTY3
        if (dut.wr_esc && dut.word == 4'd7 && dut.armed) begin
            if (($realtime - t_frame) / 1000.0 > worst_compute_us)
                worst_compute_us = ($realtime - t_frame) / 1000.0;
        end
    end

    // overrun = firmware missed a sample; must never happen in normal flight
    integer overruns = 0;
    reg     ovr_d = 0;
    always @(posedge clk) begin
        ovr_d <= dut.i_imu.overrun;
        if (dut.i_imu.overrun && !ovr_d) overruns = overruns + 1;
    end

    // ------------------------------------------------------------------
    // Checking helpers
    // ------------------------------------------------------------------
    integer errors = 0, checks = 0;

    task automatic check(input bit cond, input string what);
        begin
            checks = checks + 1;
            if (cond) $display("[%8.3f ms]   ok  : %s", $realtime / 1.0e6, what);
            else begin
                errors = errors + 1;
                $display("[%8.3f ms]  FAIL : %s", $realtime / 1.0e6, what);
            end
        end
    endtask

    task automatic wait_ms(input real ms);
        begin #(ms * 1.0e6); end
    endtask

    // wait until an integer counter passes a value, or time out
    task automatic wait_count(ref integer counter, input integer target_val, input real timeout_ms, output bit ok);
        realtime t0;
        begin
            t0 = $realtime;
            while (counter < target_val && ($realtime - t0) < timeout_ms * 1.0e6) #100_000;
            ok = (counter >= target_val);
        end
    endtask

    task automatic show(input string tag);
        $display("[%8.3f ms]        %s: roll %6.2f  pitch %6.2f deg | rates %6.1f %6.1f %6.1f deg/s | motors %4.0f %4.0f %4.0f %4.0f us",
                 $realtime / 1.0e6, tag, roll_deg(), pitch_deg(), p * RAD2DEG, q * RAD2DEG, r * RAD2DEG,
                 cmd[0], cmd[1], cmd[2], cmd[3]);
    endtask

    function automatic bit motors_are(input real us);
        motors_are = absr(cmd[0] - us) < 1.5 && absr(cmd[1] - us) < 1.5 &&
                     absr(cmd[2] - us) < 1.5 && absr(cmd[3] - us) < 1.5;
    endfunction

    function automatic real motor_avg;
        motor_avg = (cmd[0] + cmd[1] + cmd[2] + cmd[3]) / 4.0;
    endfunction

    // peak tracking for disturbance tests
    real peak_roll = 0.0;
    reg  track_peak = 0;
    always #1_000_000 if (track_peak && absr(roll_deg()) > peak_roll) peak_roll = absr(roll_deg());

    bit     ok;
    integer base;
    real    yaw_rate;

    // ------------------------------------------------------------------
    // Flight scenario
    // ------------------------------------------------------------------
    initial begin
        $display("== tb_soc: firmware %s ==", `FW_HEX);

        // The drone is "held in the air" tilted: 15 deg right, 10 deg nose up.
        phi   =  15.0 / RAD2DEG;
        theta = -10.0 / RAD2DEG;

        // reset, with the QSPI latency strap on the data pins
        repeat (4) @(posedge clk);
        rst_n = 0;
        repeat (12) @(posedge clk);
        #2 rst_n = 1;                                   // release while clk is high

        // ---- 1. boot ----
        wait_count(seen_ready, 1, 400.0, ok);
        check(ok, "firmware boots, finds the IMU, calibrates and reports ready");
        check(seen_imu_id == 1, "WHO_AM_I read over I2C = 0x68");
        check(seen_fault == 0, "no self-test fault (chip ID, multiplier)");
        check(i_imu.regs[8'h6B] == 8'h01 && i_imu.regs[8'h1B] == 8'h08 && i_imu.regs[8'h1C] == 8'h10,
              "MPU6050 configured: awake, +-500 deg/s, +-8 g");
        wait_ms(10);
        check(motors_are(1000.0), "disarmed: ESCs get 1000 us (stop) pulses");
        check(!dut.armed, "hardware not armed after boot");

        // ---- 2. arm ----
        rc_w[4] = 2000;
        wait_count(seen_arm, 1, 200.0, ok);
        check(ok, "arm switch + low throttle -> ARM");
        wait_ms(10);
        check(motors_are(1100.0) && dut.armed, "armed at zero throttle: motors idle at 1100 us");

        // ---- 3. take-off throttle: must level itself from 15 / -10 deg ----
        show("before");
        rc_w[2] = 1500;
        wait_ms(250); show("t+0.25s");
        wait_ms(250); show("t+0.50s");
        wait_ms(400); show("t+0.90s");
        check(absr(roll_deg()) < 2.0 && absr(pitch_deg()) < 2.0, "self-levels from 15/-10 deg to within 2 deg in 0.9 s");
        check(absr(p * RAD2DEG) < 10.0 && absr(q * RAD2DEG) < 10.0, "rotation has settled (< 10 deg/s)");
        check(absr(motor_avg() - 1500.0) < 15.0, "average motor command follows the throttle stick (1500 us)");

        // ---- 4. stick commands ----
        rc_w[0] = 1700;                                 // roll right 200 us = 12 deg
        wait_ms(800); show("roll stick +200us");
        check(roll_deg() > 10.0 && roll_deg() < 14.0, "roll stick right: settles near +12 deg");
        check(absr(pitch_deg()) < 2.0, "pitch stays level while rolling");
        rc_w[0] = 1500; rc_w[1] = 1300;                 // pitch back 200 us = -12 deg (nose up)
        wait_ms(800); show("pitch stick -200us");
        check(pitch_deg() < -10.0 && pitch_deg() > -14.0, "pitch stick back: settles near -12 deg");
        check(absr(roll_deg()) < 2.0, "roll returns to level");
        rc_w[1] = 1500;
        wait_ms(600);

        // ---- 5. gust: 0.15 N m on the roll axis for 100 ms ----
        peak_roll = 0.0; track_peak = 1;
        dist_roll = 0.15; wait_ms(100); dist_roll = 0.0;
        wait_ms(700); track_peak = 0; show("after gust");
        $display("[%8.3f ms]        gust pushed roll to %0.1f deg at most", $realtime / 1.0e6, peak_roll);
        check(peak_roll < 20.0, "gust: excursion stays below 20 deg");
        check(absr(roll_deg()) < 2.0 && absr(pitch_deg()) < 2.0, "gust: back to level within 0.7 s");

        // ---- 6. yaw ----
        rc_w[3] = 1700;                                 // stick right: nose right = negative rate
        wait_ms(600); show("yaw stick +200us");
        yaw_rate = r * RAD2DEG;
        check(yaw_rate < -65.0 && yaw_rate > -95.0, "yaw stick right: turns right at about 79 deg/s");
        check(absr(roll_deg()) < 3.0 && absr(pitch_deg()) < 3.0, "stays level while yawing");
        rc_w[3] = 1500;
        wait_ms(300);

        // ---- 7. tuning commands over UART while flying ----
        uart_send("G10515\n");
        wait_count(seen_ok, 1, 50.0, ok);
        check(ok && dut.armed, "UART gain command accepted in flight");
        uart_send("S\n");
        wait_count(seen_gains, 1, 50.0, ok);
        check(ok, "UART gain dump answered");
        uart_send("Gz0000\n");
        wait_ms(20);
        check(seen_ok == 1, "malformed command rejected");

        // loop timing so far (before any fault injection)
        $display("[%8.3f ms]        %0d control frames; worst-case compute finishes %0.0f us after frame start (budget 2500 us)",
                 $realtime / 1.0e6, n_frames, worst_compute_us);
        check(overruns == 0, "no sensor sample was ever missed (loop always finished in time)");
        check(worst_compute_us < 2000.0, "control computation has > 20% timing margin");
        check(n_telemetry > 20, "telemetry stream decoded");
        check(i_imu.protocol_errors == 0, "I2C protocol clean for the whole flight");

        // ---- 8. sensor unplugged in flight ----
        base = seen_disarm;
        imu_fault = 1;
        wait_count(seen_imu_fault, 1, 60.0, ok);
        check(ok, "IMU stops answering -> firmware reports IMU FAULT");
        wait_ms(10);
        check(seen_disarm == base + 1 && motors_are(1000.0) && !dut.armed, "IMU fault: disarmed, motors stopped");
        imu_fault = 0;
        physics_on = 0;                                  // "caught by hand": freeze and level the model
        phi = 3.0 / RAD2DEG; theta = -2.0 / RAD2DEG; p = 0; q = 0; r = 0; p_f = 0; q_f = 0; r_f = 0;
        f[0] = 0; f[1] = 0; f[2] = 0; f[3] = 0;
        physics_on = 1;

        // ---- 9. re-arm needs the switch to be cycled ----
        rc_w[2] = 1000;
        wait_ms(100);
        check(seen_arm == 1 && !dut.armed, "no automatic re-arm while the switch is still on");
        rc_w[4] = 1000; wait_ms(60);
        rc_w[4] = 2000;
        wait_count(seen_arm, 2, 200.0, ok);
        check(ok, "re-armed after cycling the switch");
        rc_w[2] = 1400;
        wait_ms(700); show("flying again");
        check(absr(roll_deg()) < 2.0 && absr(pitch_deg()) < 2.0, "level again after re-arm");

        // ---- 10. radio link lost in flight ----
        base = seen_disarm;
        rc_en = 0;
        wait_count(seen_failsafe, 1, 250.0, ok);
        check(ok, "radio silent for 100 ms -> FAILSAFE");
        wait_ms(300); show("failsafe descent");
        check(dut.armed && motor_avg() < 1400.0 - 60.0 && motor_avg() > 1150.0, "failsafe: throttle ramping down, still stabilising");
        check(absr(roll_deg()) < 3.0 && absr(pitch_deg()) < 3.0, "failsafe: held level");
        wait_count(seen_disarm, base + 1, 800.0, ok);
        wait_ms(10);
        check(ok && motors_are(1000.0) && !dut.armed, "failsafe ends with motors stopped");
        rc_en = 1;
        wait_ms(150);
        check(!dut.armed && seen_arm == 2, "link returns with switch on: stays disarmed");

        // ---- 11. CPU crash in flight: only the hardware can save the day ----
        physics_on = 0;
        phi = 0; theta = 0; p = 0; q = 0; r = 0; p_f = 0; q_f = 0; r_f = 0;
        f[0] = 0; f[1] = 0; f[2] = 0; f[3] = 0;
        physics_on = 1;
        rc_w[2] = 1000; rc_w[4] = 1000; wait_ms(60);
        rc_w[4] = 2000;
        wait_count(seen_arm, 3, 200.0, ok);
        rc_w[2] = 1600;
        wait_ms(200);
        check(ok && dut.armed && motor_avg() > 1550.0, "flying at 1600 us before the crash");
        quiet = 1;
        flash_fault = 1;                                 // flash now returns zeros: firmware is gone
        wait_ms(35);
        check(dut.i_failsafe.tripped && dut.kill, "watchdog tripped within 35 ms of the CPU dying");
        check(motors_are(1000.0) && !dut.armed, "hardware forced all four motors to 1000 us");
        base = n_pulse[0];
        wait_ms(100);
        check(motors_are(1000.0) && n_pulse[0] > base + 30, "motors stay stopped; ESC pulses keep coming so ESCs stay calm");

        $display("== %0d checks, %0d errors, %0d uart lines, %0d telemetry frames ==", checks, errors, n_lines, n_telemetry);
        if (errors == 0) $display("PASS tb_soc"); else $display("FAIL tb_soc");
        $finish;
    end

    // global safety net
    initial begin
        #20_000_000_000.0;
        $display("FAIL tb_soc (timeout)");
        $finish;
    end

endmodule
