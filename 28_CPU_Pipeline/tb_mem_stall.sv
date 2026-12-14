// ---------------------------------------------------------------------------
// tb_mem_stall -- directed unit test for the Mem_stall freeze FSM.
//
// Models the sdram_adapter's CPU-side handshake:
//   req_ready = !request_active && !done   (adapter idle, can latch a new req)
//   a request is accepted on (sdram_req && req_ready); it pulses done one
//   cycle after a fixed LAT, then holds request_active for TAIL extra cycles
//   so back-to-back requests exercise the "not ready at launch" (IDLE->REQ)
//   path.
//
// Checks:
//   A. non-SDRAM access  -> mem_busy=0, capture=1 every cycle (no stall)
//   B. SDRAM access      -> mem_busy=1 & capture=0 while in flight;
//                            capture=1 & mem_busy=0 on the done cycle
//   C. exactly one accept (issue) per transaction (no double-issue)
//   D. both transactions complete (done_count == 2)
// ---------------------------------------------------------------------------
`timescale 1ns/1ps
module tb_mem_stall;
    logic clk = 0;
    always #5 clk = ~clk;

    logic reset = 1;
    logic mem_access, is_sdram;
    logic req_ready, done;
    logic mem_busy, sdram_req, capture;

    Mem_stall dut (
        .clk(clk), .reset(reset),
        .mem_access(mem_access), .is_sdram(is_sdram),
        .req_ready(req_ready), .done(done),
        .mem_busy(mem_busy), .sdram_req(sdram_req), .capture(capture)
    );

    // ---- behavioral adapter (CPU-side contract) ----
    localparam int LAT  = 4;   // cycles from accept to done
    localparam int TAIL = 2;   // extra busy cycles after done
    logic       active, tail;
    logic [7:0] cnt;

    assign req_ready = !(active || tail) && !done;

    int pending = 0, done_count = 0, errors = 0;

    always_ff @(posedge clk) begin
        if (reset) begin
            active <= 0; tail <= 0; done <= 0; cnt <= 0;
        end else begin
            done <= 1'b0;
            if (!active && !tail && sdram_req && req_ready) begin
                active <= 1'b1; cnt <= LAT;
            end
            else if (active) begin
                if (cnt == 1) begin active <= 0; done <= 1; tail <= 1; end
                else cnt <= cnt - 1;
            end
            else if (tail) begin
                tail <= 0;
            end
        end
    end

    always_ff @(posedge clk) begin
        if (!reset) begin
            if (sdram_req && req_ready) begin
                pending++;
                $display("  t=%0t ACCEPT (pending=%0d dut.state=%0d)", $time, pending, dut.state);
                if (pending > 1) begin $display("FAIL: double-issue — two accepts with no done between"); errors++; end
            end
            if (done) begin
                if (pending != 1) begin $display("FAIL: done with pending=%0d (expected 1)", pending); errors++; end
                pending = 0; done_count++;
                $display("  t=%0t DONE   #%0d", $time, done_count);
            end
        end
    end

    // ---- timed assertions (sampled just after each edge) ----
    always @(posedge clk) if (!reset) begin
        #1;
        if (done) begin
            if (capture !== 1'b1) begin $display("FAIL: done cycle capture=%b", capture); errors++; end
            if (mem_busy !== 1'b0) begin $display("FAIL: done cycle mem_busy=%b", mem_busy); errors++; end
        end
        if (active) begin
            if (mem_busy !== 1'b1) begin $display("FAIL: in-flight mem_busy=%b", mem_busy); errors++; end
            if (capture !== 1'b0) begin $display("FAIL: in-flight capture=%b", capture); errors++; end
        end
    end

    initial begin
        repeat (2) @(posedge clk);
        reset <= 0;

        // ---- Phase A: non-SDRAM access is transparent ----
        is_sdram <= 0; mem_access <= 1;
        repeat (4) begin
            @(posedge clk); #1;
            if (mem_busy !== 1'b0) begin $display("FAIL A: non-sdram mem_busy=%b", mem_busy); errors++; end
            if (capture !== 1'b1) begin $display("FAIL A: non-sdram capture=%b", capture); errors++; end
        end
        $display("Phase A (non-SDRAM transparent) done");

        // ---- Phase B: two back-to-back SDRAM accesses ----
        @(negedge clk); is_sdram = 1; mem_access = 1;
        wait (done_count == 2);
        mem_access = 0; is_sdram = 0;   // deassert immediately so no 3rd access launches
        repeat (2) @(posedge clk);

        // ---- summary ----
        if (done_count != 2) begin $display("FAIL D: expected 2 done, got %0d", done_count); errors++; end
        if (pending != 0) begin $display("FAIL: transaction left pending=%0d", pending); errors++; end

        if (errors == 0) $display("PASS: mem stall FSM — freeze, capture-on-done, single-issue all correct (done=%0d)", done_count);
        else             $display("FAIL: %0d error(s)", errors);
        $finish;
    end
endmodule
