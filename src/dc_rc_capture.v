/*
 * D_chip - drone flight-controller SoC
 * dc_rc_capture: measures the radio receiver's stick signals.
 *
 * PWM mode (default): one wire per channel, each carrying a 1000..2000 us pulse.
 *        rc_in[n] : ____|~~~~~~~~~~|______      width = stick position
 *   A counter runs (in microseconds) while the pin is high and the value is
 *   stored when the pin falls.
 *
 * PPM mode: all channels on rc_in[0], one after another. The time between two
 *   rising edges is one channel; a long gap (> 2047 us) marks the frame start.
 *        rc_in[0] : _|~|___|~|_____|~|___ ... _|~|____________________|~|__
 *                    <-ch1-><--ch2-->              <---- sync gap ---->
 *
 * A measurement is only accepted if it is plausible (768..2046 us), so a glitch
 * cannot become a stick command. Every accepted pulse resets an age timer;
 * if no pulse arrives for TIMEOUT ms the link is declared lost.
 *
 * Register map (word index = addr):
 *   0..4 CH0..CH4  R   [10:0] last accepted width in us
 *   5 STATUS       R   [4:0] fresh (new value since last clear) [8] rc_lost [23:16] age in ms
 *                  W   write 1 to a fresh bit to clear it
 *   6 CFG          RW  [0] PPM mode   [15:8] link timeout in ms (reset 100)
 *
 * Copyright (c) 2026 Aditya Vardhan
 * SPDX-License-Identifier: Apache-2.0
 */
`default_nettype none

module dc_rc_capture (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        us_tick,
    input  wire        ms_tick,

    input  wire [4:0]  rc_in,        // already synchronised to clk

    input  wire [2:0]  addr,
    input  wire        wr,
    input  wire [31:0] wdata,
    output reg  [31:0] rdata,

    output wire        rc_lost
);

    reg        ppm_mode;
    reg [7:0]  timeout;
    reg [7:0]  age;
    reg [4:0]  fresh;
    reg [2:0]  ppm_idx;          // which channel the next PPM gap belongs to (5..7 = wait for sync)

    wire [10:0] cnt   [0:4];
    wire [4:0]  rise;
    wire [4:0]  fall;
    wire [4:0]  plaus;
    wire [4:0]  sat;
    reg  [10:0] width [0:4];

    // ---------------------------------------------------------------------
    // One pulse-width counter per channel
    // ---------------------------------------------------------------------
    genvar i;
    generate
        for (i = 0; i < 5; i = i + 1) begin : g_ch
            reg [10:0] c;
            reg        prev;

            // In PPM mode channel 0 times edge-to-edge, so it counts always.
            wire count_en = rc_in[i] | ((i == 0) ? ppm_mode : 1'b0);

            assign rise[i]  = rc_in[i] & ~prev;
            assign fall[i]  = ~rc_in[i] & prev;
            assign sat[i]   = &c;                                   // 2047 = too long
            assign plaus[i] = (c[10] | (c[9] & c[8])) & ~sat[i];     // 768..2046 us
            assign cnt[i]   = c;

            always @(posedge clk) begin
                if (!rst_n) begin
                    c    <= 11'd0;
                    prev <= 1'b0;
                end else begin
                    prev <= rc_in[i];
                    if (rise[i])                          c <= 11'd0;
                    else if (us_tick && count_en && !sat[i]) c <= c + 11'd1;
                end
            end
        end
    endgenerate

    // ---------------------------------------------------------------------
    // Decide when a measurement is accepted, and into which channel it goes
    // ---------------------------------------------------------------------
    wire       ppm_edge   = ppm_mode & rise[0];
    wire       ppm_sync   = ppm_edge & sat[0];                       // long gap: frame start
    wire       ppm_accept = ppm_edge & plaus[0] & (ppm_idx < 3'd5);

    reg [4:0] accept;     // one bit per channel: store a new width this clock
    // Each always block gets its own loop variable: sharing one integer between
    // a combinational and a clocked block gives it two drivers, which the
    // LibreLane synthesis check rejects.
    integer k;      // combinational loop below
    integer j;      // clocked loop
    always @(*) begin
        for (k = 0; k < 5; k = k + 1) begin
            if (ppm_mode) accept[k] = ppm_accept && (ppm_idx == k[2:0]);
            else          accept[k] = fall[k] & plaus[k];
        end
    end

    wire alive = |accept;

    always @(posedge clk) begin
        if (!rst_n) begin
            ppm_mode <= 1'b0;
            timeout  <= 8'd100;
            age      <= 8'hFF;        // "lost" until the first good pulse
            fresh    <= 5'd0;
            ppm_idx  <= 3'd7;
            for (j = 0; j < 5; j = j + 1) width[j] <= 11'd0;
        end else begin
            // store accepted widths (PPM always measures with counter 0)
            for (j = 0; j < 5; j = j + 1)
                if (accept[j]) width[j] <= ppm_mode ? cnt[0] : cnt[j];

            // PPM channel pointer
            if (ppm_sync)                     ppm_idx <= 3'd0;
            else if (ppm_accept)              ppm_idx <= ppm_idx + 3'd1;
            else if (ppm_edge && !plaus[0])   ppm_idx <= 3'd7;      // bad gap: wait for next sync

            // link age
            if (alive)                         age <= 8'd0;
            else if (ms_tick && age != 8'hFF)  age <= age + 8'd1;

            // fresh flags: set on accept, cleared by writing 1
            fresh <= (fresh & ~((wr && addr == 3'd5) ? wdata[4:0] : 5'd0)) | accept;

            if (wr && addr == 3'd6) begin
                ppm_mode <= wdata[0];
                timeout  <= wdata[15:8];
            end
        end
    end

    assign rc_lost = (age >= timeout);

    always @(*) begin
        case (addr)
            3'd0, 3'd1, 3'd2, 3'd3, 3'd4: rdata = {21'd0, width[addr]};
            3'd5:    rdata = {8'd0, age, 7'd0, rc_lost, 3'd0, fresh};
            3'd6:    rdata = {16'd0, timeout, 7'd0, ppm_mode};
            default: rdata = 32'd0;
        endcase
    end

endmodule
