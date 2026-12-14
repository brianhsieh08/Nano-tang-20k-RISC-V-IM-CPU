// ---------------------------------------------------------------------------
// tb_full -- whole-pipeline functional test (RV32I + M subset).
//
// Loads prog_full.hex (40 self-checking tests). The program uses a dedicated
// COMMITTED done-flag in x30 (only a retiring instruction can write it, so
// wrong-path fetches can't fake it):
//   x30 = 1  -> all tests passed
//   x30 = 2  -> a test failed; gp (x3) holds the failing test number
// ---------------------------------------------------------------------------
`timescale 1ns/1ps

// Program image. Override at build time with -DINIT_FILE_PATH (see build.sh HEX=).
`ifndef INIT_FILE_PATH
  `define INIT_FILE_PATH "prog_full.hex"
`endif

module tb;
    `include "prog_full_defs.svh"

    localparam int TIMEOUT = 500000;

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
    logic        sdram_mem_ready = 1'b1;
    logic        sdram_mem_done  = 1'b0;
    logic [31:0] sdram_mem_rdata = 32'd0;

    logic [22:0] fetch_addr;
    logic        fetch_hit   = 1'b0;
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

    int   cyc;
    logic [31:0] flag, gp;

    initial begin
        cyc = 0;
        repeat (3) @(posedge clk);
        reset <= 0;

        flag = 0;
        while (cyc < TIMEOUT && flag == 0) begin
            @(posedge clk); cyc++;
            flag = dut.regfile_inst.registers[30];
        end

        // drain the pipeline: x30 is written by an instruction BEFORE x3(=1),
        // so x3 has not committed at the instant x30 first reads 1. Let the
        // younger writeback(s) retire before sampling gp.
        repeat (16) begin @(posedge clk); cyc++; end
        flag = dut.regfile_inst.registers[30];

        gp = dut.regfile_inst.registers[3];
        $display("------------------------------------------------------------");
        $display("tb_full: cycles=%0d  flag(x30)=%0d  gp(x3)=%0d  pc_out=0x%08h",
                 cyc, flag, gp, dut.pc_out);
        if (flag == 1 && gp == 1)
            $display("PASS: all %0d checks passed (RV32I+M: ALU, shifts, SLT/SLTU, LUI/AUIPC, JAL/JALR, 6 branches, LB/LH/LW/LBU/LHU, SB/SH/SW, MUL, DIV/REM, FENCE)", CODE_WORDS);
        else if (flag == 2) begin
            $display("FAIL: test #%0d failed", gp);
            $display("  x5=%0d(0x%08h) x6=%0d(0x%08h) x7=%0d(0x%08h) x8=%0d(0x%08h)",
                     $signed(dut.regfile_inst.registers[5]), dut.regfile_inst.registers[5],
                     $signed(dut.regfile_inst.registers[6]), dut.regfile_inst.registers[6],
                     $signed(dut.regfile_inst.registers[7]), dut.regfile_inst.registers[7],
                     $signed(dut.regfile_inst.registers[8]), dut.regfile_inst.registers[8]);
        end
        else
            $display("FAIL: TIMEOUT / hang (flag=%0d, gp=%0d, pc_out=0x%08h)", flag, gp, dut.pc_out);
        $display("------------------------------------------------------------");
        $finish;
    end
endmodule
