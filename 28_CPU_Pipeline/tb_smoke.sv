// ---------------------------------------------------------------------------
// tb_smoke -- minimal regression for the integrated pipeline.
//
// Runs one short program on the real CPU_pipeline (BRAM only, no SDRAM) and
// checks the register file. Exercises: ALU, EX/MEM forwarding (add x4,x3,x3),
// store+load (sw/lw to 0x200), load-use forwarding (add x7,x6,x1 right after
// lw x6), and a taken branch flush (beq x0,x0,+8 skips addi x8).
//
// Expected: x1=5 x2=7 x3=12 x4=24 x5=100 x6=24 x7=29 x8=0(skipped) x9=1
// ---------------------------------------------------------------------------
`timescale 1ns/1ps

// Program image. Override at build time (see build.sh SMOKE_HEX=...):
`ifndef INIT_FILE_PATH
  `define INIT_FILE_PATH "prog_smoke.hex"
`endif

module tb;
    logic clk = 0;
    always #5 clk = ~clk;

    logic reset = 1;
    logic [31:0] result;
    logic        uart_wr_en;
    logic [7:0]  uart_wr_data;
    logic        uart_busy = 0;

    logic        sdram_mem_req, sdram_mem_we;
    logic [22:0] sdram_mem_addr;
    logic [7:0]  sdram_mem_wdata;
    logic [31:0] sdram_mem_wdata32;
    logic [3:0]  sdram_mem_wmask;
    logic        sdram_mem_ready = 1'b1;   // PHY idle: no SDRAM access in this program
    logic        sdram_mem_done  = 1'b0;
    logic [31:0] sdram_mem_rdata = 32'd0;

    logic [22:0] fetch_addr;
    logic        fetch_hit   = 1'b0;       // unused (tied off in DUT)
    logic [31:0] fetch_rdata = 32'd0;

    logic [31:0] video_fb_base;
    logic        video_enable;
    logic        video_display_valid = 1'b0;
    logic        gpio_input = 1'b0;

    CPU_pipeline #(
        .INIT_FILE(`INIT_FILE_PATH)
    ) dut (
        .clk(clk), .reset(reset),
        .result(result),
        .uart_wr_en(uart_wr_en), .uart_wr_data(uart_wr_data), .uart_busy(uart_busy),
        .sdram_mem_req(sdram_mem_req), .sdram_mem_ready(sdram_mem_ready),
        .sdram_mem_we(sdram_mem_we), .sdram_mem_addr(sdram_mem_addr),
        .sdram_mem_wdata(sdram_mem_wdata), .sdram_mem_done(sdram_mem_done),
        .sdram_mem_rdata(sdram_mem_rdata), .sdram_mem_wdata32(sdram_mem_wdata32),
        .sdram_mem_wmask(sdram_mem_wmask),
        .fetch_addr(fetch_addr), .fetch_hit(fetch_hit), .fetch_rdata(fetch_rdata),
        .video_fb_base(video_fb_base), .video_enable(video_enable),
        .video_display_valid(video_display_valid), .gpio_input(gpio_input)
    );

    int errors = 0;

    task automatic check(int r, int exp, string name);
        logic [31:0] got;
        got = dut.regfile_inst.registers[r];
        if (got !== exp[31:0]) begin
            $display("FAIL: %s -> x%0d = %0d (0x%08h), expected %0d", name, r, got, got, exp);
            errors++;
        end
    endtask

    initial begin
        repeat (3) @(posedge clk);
        reset <= 0;
        repeat (60) @(posedge clk);
        #1;

        check(1, 5,   "addi x1");
        check(2, 7,   "addi x2");
        check(3, 12,  "add x3,x1,x2");
        check(4, 24,  "add x4,x3,x3 (EX/MEM fwd)");
        check(5, 100, "addi x5");
        check(6, 24,  "lw x6 (store/load)");
        check(7, 29,  "add x7,x6,x1 (load-use + MEM/WB fwd)");
        check(8, 0,   "addi x8 skipped by branch");
        check(9, 1,   "addi x9 (after branch)");

        if (errors == 0)
            $display("PASS: smoke — ALU, forwarding, store/load, load-use, branch flush all correct (result=%0d)", result);
        else
            $display("FAIL: %0d error(s)", errors);
        $finish;
    end
endmodule
