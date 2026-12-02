/*
 * D_chip - drone flight-controller SoC
 * dc_i2c_imu: I2C master with a built-in "sensor burst reader" for the MPU6050.
 *
 * The firmware never bit-bangs. It writes ONE command word and the hardware
 * runs the whole I2C transaction:
 *
 *   write 1 register :  S  dev+W A  reg A  data A  P
 *   read N registers :  S  dev+W A  reg A  Sr dev+R A  d0 A d1 A ... dN-1 N  P
 *
 * Up to 14 bytes are stored, which is exactly the MPU6050 block
 * ACCEL_X/Y/Z, TEMP, GYRO_X/Y/Z (7 big-endian 16-bit words from reg 0x3B).
 * They are presented to the CPU as 7 sign-extended words, ready to use.
 *
 * AUTO mode: the stored read command is re-run on every `trig` pulse
 * (the PWM frame start), so the gyro is sampled by hardware at an exact
 * rate with zero software jitter. The firmware just waits for DONE.
 *
 * Every bit takes 4 quarter-periods ("phases"):
 *   phase 0: SCL goes low      phase 1: SDA changes (SCL is safely low)
 *   phase 2: SCL goes high     phase 3: SDA is sampled (middle of SCL high)
 * SDA therefore only moves while SCL is low, except for START and STOP.
 *
 * Pins: SCL is push-pull (fine: one master, MPU6050 never stretches the clock).
 *       SDA uses two pins because Tiny Tapeout's bidirectional pins are all
 *       taken by the QSPI memory: sda_o = 0 pulls the line low through an
 *       external diode, sda_o = 1 releases it; sda_i reads the line.
 *
 * Register map (word index = addr):
 *   0 CMD     W  [6:0] device address  [7] 1 = read, 0 = write
 *                [15:8] register       [23:16] byte to write
 *                [27:24] bytes to read minus 1 (0..13)   [31] AUTO
 *                (ignored while busy)
 *     STATUS  R  [0] busy [1] done [2] nack [3] overrun [8] auto
 *   1 DIV     RW [7:0] clock cycles per quarter bit, minus 1 (reset 47 -> 333 kHz @ 64 MHz)
 *   2 CLEAR   W  write 1 to clear: [1] done [2] nack [3] overrun ; [8] = 1 stops AUTO
 *   4..10 DATA0..6  R  sign-extended {byte[2n], byte[2n+1]}
 *
 * Copyright (c) 2026 Aditya Vardhan
 * SPDX-License-Identifier: Apache-2.0
 */
`default_nettype none

module dc_i2c_imu (
    input  wire        clk,
    input  wire        rst_n,

    input  wire [3:0]  addr,
    input  wire        wr,
    input  wire [31:0] wdata,
    output reg  [31:0] rdata,

    input  wire        trig,        // sample trigger for AUTO mode

    output reg         scl_o,
    output reg         sda_o,       // 0 = pull SDA low, 1 = release
    input  wire        sda_i,       // already synchronised to clk

    output wire        done_o
);

    localparam [3:0] ST_IDLE  = 4'd0,
                     ST_START = 4'd1,   // START from an idle bus
                     ST_DEVW  = 4'd2,   // send device address + write bit
                     ST_REG   = 4'd3,   // send register number
                     ST_WDAT  = 4'd4,   // send the data byte (write command)
                     ST_RSTA  = 4'd5,   // repeated START
                     ST_DEVR  = 4'd6,   // send device address + read bit
                     ST_RDAT  = 4'd7,   // receive bytes
                     ST_STOP  = 4'd8;

    // ---- command and status registers ----
    reg [6:0]  c_dev;
    reg        c_rw;
    reg [7:0]  c_reg;
    reg [7:0]  c_wdat;
    reg [3:0]  c_len;      // bytes to read - 1
    reg        auto;
    reg        done, nack, overrun;
    reg [7:0]  div;

    // ---- engine ----
    reg [3:0]   st;
    reg [1:0]   ph;        // quarter-bit phase
    reg [7:0]   divc;
    reg [3:0]   bitc;      // 0..7 data bits, 8 = ACK slot
    reg [7:0]   sh;        // shift register
    reg [3:0]   idx;       // which byte of the burst
    reg [111:0] buffer;    // 14 received bytes, byte n at [8n +: 8]

    wire busy      = (st != ST_IDLE);
    wire tick      = (divc == 8'd0);
    wire ack_slot  = bitc[3];
    wire last_byte = (idx == c_len);

    wire cmd_wr     = wr && (addr == 4'd0);
    wire start_cmd  = cmd_wr && !busy;
    wire start_auto = auto && trig && !busy && !cmd_wr;

    assign done_o = done;

    always @(posedge clk) begin
        if (!rst_n) begin
            st      <= ST_IDLE;
            ph      <= 2'd0;
            divc    <= 8'd0;
            bitc    <= 4'd0;
            sh      <= 8'd0;
            idx     <= 4'd0;
            scl_o   <= 1'b1;
            sda_o   <= 1'b1;
            c_dev   <= 7'h68;
            c_rw    <= 1'b0;
            c_reg   <= 8'd0;
            c_wdat  <= 8'd0;
            c_len   <= 4'd0;
            auto    <= 1'b0;
            done    <= 1'b0;
            nack    <= 1'b0;
            overrun <= 1'b0;
            div     <= 8'd47;
        end else begin
            // ---------------- registers ----------------
            if (wr && addr == 4'd1) div <= wdata[7:0];
            if (wr && addr == 4'd2) begin
                if (wdata[1]) done    <= 1'b0;
                if (wdata[2]) nack    <= 1'b0;
                if (wdata[3]) overrun <= 1'b0;
                if (wdata[8]) auto    <= 1'b0;
            end

            if (start_cmd) begin
                c_dev  <= wdata[6:0];
                c_rw   <= wdata[7];
                c_reg  <= wdata[15:8];
                c_wdat <= wdata[23:16];
                c_len  <= (wdata[27:24] > 4'd13) ? 4'd13 : wdata[27:24];
                auto   <= wdata[31] & wdata[7];      // AUTO only makes sense for reads
            end

            // The sample trigger arrived but the previous sample was not
            // finished or not collected: tell the firmware it lost one.
            if (auto && trig && (busy || done)) overrun <= 1'b1;

            // ---------------- engine ----------------
            if (!busy) begin
                divc <= div;
                ph   <= 2'd0;
                if (start_cmd || start_auto) begin
                    st   <= ST_START;
                    idx  <= 4'd0;
                    done <= 1'b0;
                    nack <= 1'b0;
                end
            end else begin
                divc <= tick ? div : divc - 8'd1;

                if (tick) begin
                    ph <= ph + 2'd1;

                    case (st)
                        // ---- START / repeated START: SDA falls while SCL is high ----
                        ST_START, ST_RSTA: begin
                            case (ph)
                                2'd0: if (st == ST_RSTA) scl_o <= 1'b0;
                                2'd1: sda_o <= 1'b1;
                                2'd2: scl_o <= 1'b1;
                                2'd3: begin
                                    sda_o <= 1'b0;
                                    bitc  <= 4'd0;
                                    if (st == ST_START) begin
                                        st <= ST_DEVW;
                                        sh <= {c_dev, 1'b0};
                                    end else begin
                                        st <= ST_DEVR;
                                        sh <= {c_dev, 1'b1};
                                    end
                                end
                            endcase
                        end

                        // ---- send one byte, then listen for the slave's ACK ----
                        ST_DEVW, ST_REG, ST_WDAT, ST_DEVR: begin
                            case (ph)
                                2'd0: scl_o <= 1'b0;
                                2'd1: sda_o <= ack_slot ? 1'b1 : sh[7];
                                2'd2: scl_o <= 1'b1;
                                2'd3: begin
                                    if (!ack_slot) begin
                                        sh   <= {sh[6:0], 1'b0};
                                        bitc <= bitc + 4'd1;
                                    end else begin
                                        bitc <= 4'd0;
                                        if (sda_i) begin            // nobody answered
                                            nack <= 1'b1;
                                            st   <= ST_STOP;
                                        end else begin
                                            case (st)
                                                ST_DEVW: begin st <= ST_REG; sh <= c_reg; end
                                                ST_REG:  begin
                                                    if (c_rw) st <= ST_RSTA;
                                                    else begin st <= ST_WDAT; sh <= c_wdat; end
                                                end
                                                ST_WDAT: st <= ST_STOP;
                                                default: st <= ST_RDAT;     // ST_DEVR
                                            endcase
                                        end
                                    end
                                end
                            endcase
                        end

                        // ---- receive one byte, then ACK it (NACK the last one) ----
                        ST_RDAT: begin
                            case (ph)
                                2'd0: scl_o <= 1'b0;
                                2'd1: sda_o <= ack_slot ? last_byte : 1'b1;
                                2'd2: scl_o <= 1'b1;
                                2'd3: begin
                                    if (!ack_slot) begin
                                        sh   <= {sh[6:0], sda_i};
                                        bitc <= bitc + 4'd1;
                                    end else begin
                                        bitc <= 4'd0;
                                        buffer[{idx, 3'b000} +: 8] <= sh;
                                        if (last_byte) st  <= ST_STOP;
                                        else           idx <= idx + 4'd1;
                                    end
                                end
                            endcase
                        end

                        // ---- STOP: SDA rises while SCL is high ----
                        ST_STOP: begin
                            case (ph)
                                2'd0: scl_o <= 1'b0;
                                2'd1: sda_o <= 1'b0;
                                2'd2: scl_o <= 1'b1;
                                2'd3: begin
                                    sda_o <= 1'b1;
                                    st    <= ST_IDLE;
                                    done  <= 1'b1;
                                end
                            endcase
                        end

                        default: st <= ST_IDLE;
                    endcase
                end
            end
        end
    end

    // Big-endian byte pairs -> sign-extended words
    wire [15:0] w0 = {buffer[  7:  0], buffer[ 15:  8]};
    wire [15:0] w1 = {buffer[ 23: 16], buffer[ 31: 24]};
    wire [15:0] w2 = {buffer[ 39: 32], buffer[ 47: 40]};
    wire [15:0] w3 = {buffer[ 55: 48], buffer[ 63: 56]};
    wire [15:0] w4 = {buffer[ 71: 64], buffer[ 79: 72]};
    wire [15:0] w5 = {buffer[ 87: 80], buffer[ 95: 88]};
    wire [15:0] w6 = {buffer[103: 96], buffer[111:104]};

    always @(*) begin
        case (addr)
            4'd0:    rdata = {23'd0, auto, 4'd0, overrun, nack, done, busy};
            4'd1:    rdata = {24'd0, div};
            4'd4:    rdata = {{16{w0[15]}}, w0};
            4'd5:    rdata = {{16{w1[15]}}, w1};
            4'd6:    rdata = {{16{w2[15]}}, w2};
            4'd7:    rdata = {{16{w3[15]}}, w3};
            4'd8:    rdata = {{16{w4[15]}}, w4};
            4'd9:    rdata = {{16{w5[15]}}, w5};
            4'd10:   rdata = {{16{w6[15]}}, w6};
            default: rdata = 32'd0;
        endcase
    end

endmodule
