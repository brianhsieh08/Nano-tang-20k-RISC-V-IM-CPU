// ---------------------------------------------------------------------------
//  tb_uart_rx_fifo -- tests for the buffered UART receiver (uart_rx_fifo.sv)
//
//  The receiver must keep the exact consumer interface of uart_rx.sv
//  (data / valid / pop / overrun), because program_loader.sv and
//  cpu_gpu_mmio.sv both pop with a combinational "valid && want" pulse and use
//  `data` in that same clock. What changes is that bytes which arrive while
//  nobody is reading are queued instead of overwritten.
//
//  Serial input is bit-banged at the real frame format (8N1, LSB first) with a
//  small CLK_HZ / BAUD ratio so the test runs quickly.
//
//  Run it with sim/run_uart_fifo_sim.sh.
// ---------------------------------------------------------------------------
`timescale 1ns/1ps

module tb;
    localparam int CLK_HZ = 1_000_000;
    localparam int BAUD   = 100_000;         // 10 clocks per bit
    localparam int DEPTH  = 64;              // small, so overflow is quick to reach
    localparam int BIT_NS = 1_000_000_000 / BAUD;

    logic clk = 1'b0;
    logic rst = 1'b1;
    always #500 clk = ~clk;                  // 1 MHz

    logic        rx = 1'b1;
    logic [7:0]  data;
    logic        valid, pop = 1'b0, overrun;
    logic [15:0] level;

    uart_rx_fifo #(.CLK_HZ(CLK_HZ), .BAUD(BAUD), .DEPTH(DEPTH)) dut (
        .clk, .rst, .rx, .data, .valid, .pop, .overrun, .level
    );

    int tests = 0, fails = 0;

    // watchdog: the whole test needs well under a second of simulated time
    initial begin
        #2_000_000_000;
        $display("FATAL: testbench timed out");
        $display("TESTS FAILED");
        $finish;
    end

    task automatic expect_int(input string name, input int got, input int want);
        tests++;
        if (got !== want) begin
            fails++;
            $display("FAIL  %s: got %0d, expected %0d", name, got, want);
        end else begin
            $display("pass  %s", name);
        end
    endtask

    task automatic send_byte(input logic [7:0] b);
        rx = 1'b0;                 #(BIT_NS);
        for (int i = 0; i < 8; i++) begin rx = b[i]; #(BIT_NS); end
        rx = 1'b1;                 #(BIT_NS);
    endtask

    // Pop one byte the way cpu_gpu_mmio.sv / program_loader.sv do: `data` is used
    // in the same clock in which pop is high. Returns -1 if nothing is waiting.
    task automatic pop_byte(output int b);
        @(negedge clk);
        if (valid) begin
            b   = int'(data);
            pop = 1'b1;
            @(negedge clk);
            pop = 1'b0;
        end else begin
            b = -1;
        end
    endtask

    task automatic wait_valid(input int max_clocks);
        for (int i = 0; i < max_clocks && !valid; i++) @(negedge clk);
    endtask

    function automatic logic [7:0] pat(input int i);
        return 8'((i * 37 + 11) ^ (i >> 3));
    endfunction

    initial begin
        int b, n, bad;
        repeat (5) @(posedge clk);
        rst = 1'b0;
        repeat (5) @(posedge clk);

        // ---- a single byte (a key press): appears, is read once, then gone ----
        expect_int("idle: nothing waiting", int'(valid), 0);
        send_byte(8'h77);
        wait_valid(20);
        expect_int("one byte: valid", int'(valid), 1);
        expect_int("one byte: data", int'(data), 8'h77);
        expect_int("one byte: level counts it", int'(level), 1);
        pop_byte(b);
        expect_int("one byte: popped value", b, 8'h77);
        repeat (4) @(negedge clk);
        expect_int("one byte: gone after one pop", int'(valid), 0);
        expect_int("one byte: level back to 0", int'(level), 0);
        expect_int("one byte: no overrun", int'(overrun), 0);

        // ---- a burst nobody reads: every byte is kept, in order ----
        for (int i = 0; i < 40; i++) send_byte(pat(i));
        repeat (20) @(negedge clk);
        expect_int("burst of 40 unread: level", int'(level), 40);
        expect_int("burst of 40 unread: no overrun", int'(overrun), 0);
        bad = 0;
        for (int i = 0; i < 40; i++) begin
            wait_valid(10);
            pop_byte(b);
            if (b != int'(pat(i))) bad++;
        end
        expect_int("burst of 40: all bytes read back in order", bad, 0);
        repeat (4) @(negedge clk);
        expect_int("burst of 40: empty afterwards", int'(valid), 0);

        // ---- reading while bytes keep arriving (the Arduino case) ----
        bad = 0; n = 0;
        fork
            begin
                for (int i = 0; i < 200; i++) send_byte(pat(i + 5));
            end
            begin
                // a slow reader: one pop every ~1.3 byte times, then drain
                // (bounded, so lost bytes end the test instead of hanging it)
                for (int tries = 0; tries < 400 && n < 200; tries++) begin
                    repeat (130) @(negedge clk);
                    pop_byte(b);
                    if (b >= 0) begin
                        if (b != int'(pat(n + 5))) bad++;
                        n++;
                    end
                end
            end
        join
        expect_int("200 bytes with a slow reader: all 200 received", n, 200);
        expect_int("200 bytes with a slow reader: none lost or reordered", bad, 0);
        expect_int("200 bytes with a slow reader: no overrun", int'(overrun), 0);

        // ---- back-to-back pops, one per clock (program_loader's pattern) ----
        for (int i = 0; i < 30; i++) send_byte(pat(i + 9));
        repeat (20) @(negedge clk);
        bad = 0; n = 0;
        for (int c = 0; c < 400 && n < 30; c++) begin
            @(negedge clk);
            pop = valid;                       // combinational "take it if it is there"
            if (valid) begin
                if (data != pat(n + 9)) bad++;
                n++;
            end
        end
        @(negedge clk); pop = 1'b0;
        expect_int("pop-whenever-valid: got all 30", n, 30);
        expect_int("pop-whenever-valid: each byte exactly once, in order", bad, 0);

        // ---- overflow: the bytes already queued survive, the flag is raised ----
        for (int i = 0; i < DEPTH + 30; i++) send_byte(pat(i + 3));
        repeat (20) @(negedge clk);
        expect_int("overflow: overrun flag set", int'(overrun), 1);
        n = int'(level);
        expect_int("overflow: holds at least DEPTH bytes", (n >= DEPTH) ? 1 : 0, 1);
        bad = 0;
        for (int i = 0; i < n; i++) begin
            wait_valid(10);
            pop_byte(b);
            if (b != int'(pat(i + 3))) bad++;
        end
        expect_int("overflow: the oldest bytes are intact and in order", bad, 0);
        repeat (4) @(negedge clk);
        expect_int("overflow: empty after draining", int'(valid), 0);

        // ---- still works after an overflow ----
        send_byte(8'hA5);
        wait_valid(20);
        pop_byte(b);
        expect_int("after overflow: next byte received normally", b, 8'hA5);

        $display("");
        $display("%0d checks, %0d failed", tests, fails);
        if (fails == 0) $display("ALL TESTS PASSED");
        else            $display("TESTS FAILED");
        $finish;
    end
endmodule
