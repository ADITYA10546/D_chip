// Unit test: dc_uart (loopback, bit timing, overrun, tolerance to baud mismatch)
`default_nettype none
`timescale 1ns / 1ps

module tb_uart;
    reg clk = 0;
    always #125 clk = ~clk;          // 4 MHz

    reg         rst_n = 0;
    reg  [1:0]  addr = 0;
    reg         wr = 0, rd_stb = 0;
    reg  [31:0] wdata = 0;
    wire [31:0] rdata;
    wire        txd, rx_valid;
    reg         loopback = 1;
    reg         ext_rx = 1;
    wire        rx_line = loopback ? txd : ext_rx;
    reg         s0 = 1, rxd = 1;
    always @(posedge clk) begin s0 <= rx_line; rxd <= s0; end

    // CLOCK_HZ/BAUD chosen so the reset divider is 33 (34 clocks per bit)
    dc_uart #(.CLOCK_HZ(4_000_000), .BAUD(117_647)) dut (
        .clk(clk), .rst_n(rst_n), .addr(addr), .wr(wr), .rd(rd_stb), .wdata(wdata), .rdata(rdata),
        .rxd(rxd), .txd(txd), .rx_valid_o(rx_valid));

    integer errors = 0, checks = 0;

    task automatic check(input cond, input [255:0] what);
        begin
            checks = checks + 1;
            if (!cond) begin errors = errors + 1; $display("  FAIL: %0s  (t=%0t)", what, $time); end
        end
    endtask

    task automatic bus_write(input [1:0] a, input [31:0] d);
        begin @(negedge clk); addr = a; wdata = d; wr = 1; @(negedge clk); wr = 0; end
    endtask

    reg [31:0] rd;
    task automatic bus_read(input [1:0] a);       // read with strobe, like the real bus
        begin @(negedge clk); addr = a; rd_stb = 1; #100; rd = rdata; @(negedge clk); rd_stb = 0; end
    endtask

    task automatic wait_tx_idle;
        integer guard;
        begin
            guard = 0; addr = 1;
            @(negedge clk);
            while (rdata[0] && guard < 100000) begin @(negedge clk); guard = guard + 1; end
        end
    endtask

    task automatic send_ext(input [7:0] b, input real bit_ns);
        integer n;
        begin
            ext_rx = 0; #(bit_ns);
            for (n = 0; n < 8; n = n + 1) begin ext_rx = b[n]; #(bit_ns); end
            ext_rx = 1; #(bit_ns);
        end
    endtask

    // start-bit length measurement
    realtime t_fall = 0;
    real     low_ns = 0;
    always @(negedge txd) t_fall = $realtime;
    always @(posedge txd) low_ns = $realtime - t_fall;

    integer n;
    reg [7:0] pat [0:3];
    localparam real BIT_NS = 34 * 250.0;

    initial begin
        $display("== tb_uart ==");
        pat[0] = 8'h55; pat[1] = 8'hA3; pat[2] = 8'h00; pat[3] = 8'hFF;
        repeat (8) @(negedge clk);
        rst_n = 1;
        bus_read(2);
        check(rd[12:0] == 13'd33, "reset divider computed from parameters");
        check(txd === 1'b1, "TX idles high");

        // 1. Loopback of four patterns
        for (n = 0; n < 4; n = n + 1) begin
            bus_write(0, pat[n]);
            wait_tx_idle;
            #(BIT_NS);
            bus_read(1);
            check(rd[1] == 1, "byte received");
            bus_read(0);
            check(rd[7:0] == pat[n], "loopback data matches");
            if (rd[7:0] != pat[n]) $display("        got %02x expected %02x", rd[7:0], pat[n]);
            bus_read(1);
            check(rd[1] == 0, "rx_valid cleared by reading DATA");
        end

        // 2. Bit timing: 0xFF has only the start bit low
        check(low_ns > BIT_NS - 1.0 && low_ns < BIT_NS + 1.0, "start bit is exactly DIV+1 clocks");

        // 3. A write while busy is ignored (no corruption)
        bus_write(0, 8'h3C);
        bus_write(0, 8'hFF);
        wait_tx_idle; #(BIT_NS);
        bus_read(0);
        check(rd[7:0] == 8'h3C, "write while busy ignored");

        // 4. Overrun: two bytes without reading
        bus_write(0, 8'h11); wait_tx_idle;
        bus_write(0, 8'h22); wait_tx_idle; #(BIT_NS);
        bus_read(1);
        check(rd[2] == 1, "overrun flagged");
        bus_read(0);
        check(rd[7:0] == 8'h22, "newest byte kept on overrun");
        bus_write(1, 32'h4);
        bus_read(1);
        check(rd[2] == 0, "overrun cleared");

        // 5. External sender 2% fast and 2% slow still decodes
        loopback = 0;
        #(BIT_NS * 3);
        send_ext(8'hC5, BIT_NS * 0.98); #(BIT_NS);
        bus_read(0); check(rd[7:0] == 8'hC5, "RX tolerates +2% baud");
        send_ext(8'h3A, BIT_NS * 1.02); #(BIT_NS);
        bus_read(0); check(rd[7:0] == 8'h3A, "RX tolerates -2% baud");

        // 6. A short glitch is not a byte
        ext_rx = 0; #(BIT_NS * 0.2); ext_rx = 1; #(BIT_NS * 12);
        bus_read(1); check(rd[1] == 0, "glitch on RX ignored");

        $display("  %0d checks, %0d errors", checks, errors);
        if (errors == 0) $display("PASS tb_uart"); else $display("FAIL tb_uart");
        $finish;
    end
endmodule
