/*
 * Behavioural model of an MPU6050 on an I2C bus (simulation only).
 *
 *  - answers on 7-bit address 0x68
 *  - register pointer + auto-increment, single and burst reads, register writes
 *  - registers 0x3B..0x48 (accel, temp, gyro) come from the ax..gz inputs and
 *    are frozen at the start of each read, like the real sensor
 *  - WHO_AM_I (0x75) reads 0x68
 *  - counts I2C protocol violations: a START or STOP in the middle of a byte
 *
 * SPDX-License-Identifier: Apache-2.0
 */
`default_nettype none
`timescale 1ns / 1ps

module mpu6050_model #(
    parameter [6:0] ADDR = 7'h68
) (
    input  wire               scl,
    input  wire               sda,        // the bus line (wired-AND of all drivers)
    output reg                sda_drive,  // 0 = this device pulls SDA low
    input  wire signed [15:0] ax, ay, az, temp, gx, gy, gz
);

    localparam S_IDLE = 0, S_ADDR = 1, S_PTR = 2, S_WR = 3, S_TX = 4, S_IGNORE = 5;

    reg [7:0] regs [0:127];
    reg [7:0] ptr;
    reg [7:0] sh;
    reg [7:0] txb;
    integer   state;
    integer   bitn;            // SCL rising edges seen in the current byte
    reg       master_ack;
    reg       do_ack;
    reg signed [15:0] s_ax, s_ay, s_az, s_t, s_gx, s_gy, s_gz;

    integer protocol_errors;
    integer starts, stops, bytes_written, bytes_read;

    integer n;
    initial begin
        for (n = 0; n < 128; n = n + 1) regs[n] = 8'h00;
        regs[8'h6B] = 8'h40;   // PWR_MGMT_1: asleep after power-up
        regs[8'h75] = 8'h68;   // WHO_AM_I
        sda_drive = 1'b1;
        state = S_IDLE;
        bitn = 0;
        ptr = 0;
        do_ack = 0;
        master_ack = 0;
        protocol_errors = 0;
        starts = 0; stops = 0; bytes_written = 0; bytes_read = 0;
    end

    function [7:0] reg_read(input [7:0] a);
        case (a)
            8'h3B: reg_read = s_ax[15:8];   8'h3C: reg_read = s_ax[7:0];
            8'h3D: reg_read = s_ay[15:8];   8'h3E: reg_read = s_ay[7:0];
            8'h3F: reg_read = s_az[15:8];   8'h40: reg_read = s_az[7:0];
            8'h41: reg_read = s_t[15:8];    8'h42: reg_read = s_t[7:0];
            8'h43: reg_read = s_gx[15:8];   8'h44: reg_read = s_gx[7:0];
            8'h45: reg_read = s_gy[15:8];   8'h46: reg_read = s_gy[7:0];
            8'h47: reg_read = s_gz[15:8];   8'h48: reg_read = s_gz[7:0];
            default: reg_read = regs[a[6:0]];
        endcase
    endfunction

    // START: SDA falls while SCL is high
    always @(negedge sda) if (scl === 1'b1) begin
        if (state != S_IDLE && bitn > 1) protocol_errors = protocol_errors + 1;
        starts = starts + 1;
        state = S_ADDR;
        bitn = 0;
        do_ack = 0;
        sda_drive = 1'b1;
    end

    // STOP: SDA rises while SCL is high
    always @(posedge sda) if (scl === 1'b1) begin
        if (state != S_IDLE && state != S_IGNORE && bitn > 1) protocol_errors = protocol_errors + 1;
        stops = stops + 1;
        state = S_IDLE;
        bitn = 0;
        do_ack = 0;
        sda_drive = 1'b1;
    end

    // Rising SCL: sample
    always @(posedge scl) if (state != S_IDLE && state != S_IGNORE) begin
        bitn = bitn + 1;
        if (state == S_TX) begin
            if (bitn == 9) master_ack = (sda === 1'b0);
        end else if (bitn <= 8) begin
            sh = {sh[6:0], sda};
        end
    end

    // Falling SCL: drive
    always @(negedge scl) if (state != S_IDLE && state != S_IGNORE) begin
        if (state == S_TX) begin
            if (bitn == 9) begin
                bitn = 0;
                if (master_ack) begin
                    ptr = ptr + 8'd1;
                    txb = reg_read(ptr);
                    bytes_read = bytes_read + 1;
                    sda_drive = txb[7];
                end else begin
                    sda_drive = 1'b1;
                    state = S_IGNORE;          // master said "last byte"
                end
            end else if (bitn == 8) begin
                sda_drive = 1'b1;              // release for the master's ACK
            end else if (bitn >= 1) begin
                sda_drive = txb[7 - bitn];
            end
        end else begin
            if (bitn == 8) begin
                // a full byte has arrived: decide whether to ACK it
                do_ack = 1'b1;
                case (state)
                    S_ADDR: if (sh[7:1] != ADDR) do_ack = 1'b0;
                    S_PTR:  ptr = sh;
                    S_WR:   begin
                        regs[ptr[6:0]] = sh;
                        ptr = ptr + 8'd1;
                        bytes_written = bytes_written + 1;
                    end
                    default: ;
                endcase
                if (do_ack) sda_drive = 1'b0;
                else        state = S_IGNORE;
            end else if (bitn == 9) begin
                // ACK clock finished
                bitn = 0;
                sda_drive = 1'b1;
                case (state)
                    S_ADDR: begin
                        if (sh[0]) begin
                            // read: freeze the sensor values, send first byte
                            s_ax = ax; s_ay = ay; s_az = az; s_t = temp;
                            s_gx = gx; s_gy = gy; s_gz = gz;
                            state = S_TX;
                            txb = reg_read(ptr);
                            bytes_read = bytes_read + 1;
                            sda_drive = txb[7];
                        end else begin
                            state = S_PTR;
                        end
                    end
                    S_PTR: state = S_WR;
                    default: ;
                endcase
            end
        end
    end

endmodule
