// ---------------------------------------------------------------------------
//  tb_sdram_fetch -- end-to-end check that the pipelined CPU runs a program
//  stored in SDRAM, fetched through the cache.
//
//  Wiring mirrors 28_CPU_Pipeline/pipeline_top.sv (minus the board):
//      CPU_pipeline  <->  cpu_mem_adapter  <->  sdram_contract_model
//  The model is pre-loaded with a test program at the SDRAM address that
//  CPU address 0x0008_0000 maps to ((0x80000-0x1000)>>2 = 0x1FC00).
//
//  The program is position independent (branches only, data addressed through
//  lui), so it can be dropped anywhere:
//
//      0x80000  addi x1, x0, 0
//               addi x2, x0, 0
//               addi x3, x0, 0
//      loop:    addi x2, x2, 1
//               add  x3, x3, x2
//               addi x4, x0, 100
//               blt  x2, x4, loop        # x3 = 1+2+...+100 = 5050
//               lui  x5, 0x1             # x5 = 0x1000 (first SDRAM byte)
//               sw   x3, 0(x5)           # data store through the cache
//               sw   x2, 4(x5)
//      spin:    beq  x0, x0, spin       # done
//
//  Pass = the SDRAM model holds 5050 and 100 after the CPU has run, which can
//  only happen if the CPU fetched every instruction from SDRAM through the
//  cache (the internal BRAM holds nothing but the jump stub).
//  Run with 28_CPU_Pipeline/build.sh sdram_fetch  (or ./build.sh sdram_fetch).
// ---------------------------------------------------------------------------
`timescale 1ns/1ps

`ifndef INIT_FILE_PATH
  `define INIT_FILE_PATH "boot_stub.hex"
`endif

module tb_sdram_fetch;
    localparam int CACHE_LINES = 1024;
    localparam int BUF_WORDS   = 4;
    localparam int TIMEOUT     = 20_000;

    // CPU address of the first SDRAM word (0x0008_0000), as a word index in
    // the model: (0x80000 - 0x1000) >> 2.
    localparam int PROG_WORD = (32'h0008_0000 - 32'h1000) / 4;

    logic clk = 1'b0;
    always #5 clk = ~clk;

    logic rst = 1'b1, app_ready = 1'b0;
    logic cpu_reset;
    assign cpu_reset = rst | !app_ready;

    // ---- CPU <-> cache -----------------------------------------------------
    logic        mem_req, mem_we, mem_ready, mem_done;
    logic [22:0] mem_addr;
    logic [31:0] mem_wdata, mem_rdata;
    logic [3:0]  mem_wmask;
    logic [22:0] fetch_addr;
    logic        fetch_hit;
    logic [31:0] fetch_rdata;
    logic [31:0] result;
    logic        uart_wr_en;
    logic [7:0]  uart_wr_data;

    // ---- cache <-> SDRAM model --------------------------------------------
    logic        m_req, m_we, m_ack, m_rvalid, m_wnext;
    logic [20:0] m_addr;
    logic [31:0] m_wdata, m_rdata;
    logic [3:0]  m_wmask;
    logic [8:0]  m_len;

    CPU_pipeline #(
        .INIT_FILE       (`INIT_FILE_PATH),
        .RESET_MTVEC     (32'h0000_0100),
        .FAST_FETCH      (1'b1),
        .SDRAM_WORD_WRITES(1'b1)
    ) dut (
        .clk            (clk),
        .reset          (cpu_reset),
        .result         (result),
        .uart_wr_en     (uart_wr_en),
        .uart_wr_data   (uart_wr_data),
        .uart_busy      (1'b0),
        .sdram_mem_req  (mem_req),
        .sdram_mem_ready(mem_ready),
        .sdram_mem_we   (mem_we),
        .sdram_mem_addr (mem_addr),
        .sdram_mem_wdata32(mem_wdata),
        .sdram_mem_wmask(mem_wmask),
        .sdram_mem_done (mem_done),
        .sdram_mem_rdata(mem_rdata),
        .fetch_addr     (fetch_addr),
        .fetch_hit      (fetch_hit),
        .fetch_rdata    (fetch_rdata),
        .video_fb_base  (),
        .video_enable   (),
        .video_display_valid(1'b1),
        .gpio_input     (1'b0)
    );

    cpu_mem_adapter #(
        .CACHE_LINES(CACHE_LINES),
        .BUF_WORDS  (BUF_WORDS)
    ) cache (
        .clk        (clk),
        .rst        (cpu_reset),
        .flush      (cpu_reset),
        .fetch_addr (fetch_addr),
        .fetch_hit  (fetch_hit),
        .fetch_rdata(fetch_rdata),
        .req        (mem_req),
        .req_ready  (mem_ready),
        .we         (mem_we),
        .addr       (mem_addr),
        .wdata      (mem_wdata),
        .wmask      (mem_wmask),
        .done       (mem_done),
        .rdata      (mem_rdata),
        .mem_req    (m_req),
        .mem_we     (m_we),
        .mem_addr   (m_addr),
        .mem_wdata  (m_wdata),
        .mem_wmask  (m_wmask),
        .mem_len    (m_len),
        .mem_ack    (m_ack),
        .mem_rvalid (m_rvalid),
        .mem_rdata  (m_rdata),
        .mmio_req   (),
        .mmio_we    (),
        .mmio_addr  (),
        .mmio_wdata (),
        .mmio_done  (1'b1),
        .mmio_rdata (32'd0)
    );

    sdram_contract_model #(.LAT(6)) sdram (
        .clk   (clk),
        .rst   (cpu_reset),
        .req   (m_req),
        .we    (m_we),
        .addr  (m_addr),
        .wdata (m_wdata),
        .wmask (m_wmask),
        .len   (m_len),
        .ack   (m_ack),
        .rvalid(m_rvalid),
        .wnext (m_wnext),
        .rdata (m_rdata)
    );

    // ---- program image -----------------------------------------------------
    // Hand-assembled; every instruction is position independent.
    function automatic logic [31:0] i_type(input logic [11:0] imm,
                                           input logic [4:0] rs1,
                                           input logic [2:0] funct3,
                                           input logic [4:0] rd,
                                           input logic [6:0] opcode);
        return {imm, rs1, funct3, rd, opcode};
    endfunction

    function automatic logic [31:0] r_type(input logic [6:0] funct7,
                                           input logic [4:0] rs2,
                                           input logic [4:0] rs1,
                                           input logic [2:0] funct3,
                                           input logic [4:0] rd,
                                           input logic [6:0] opcode);
        return {funct7, rs2, rs1, funct3, rd, opcode};
    endfunction

    function automatic logic [31:0] s_type(input logic [11:0] imm,
                                           input logic [4:0] rs2,
                                           input logic [4:0] rs1,
                                           input logic [2:0] funct3,
                                           input logic [6:0] opcode);
        return {imm[11:5], rs2, rs1, funct3, imm[4:0], opcode};
    endfunction

    function automatic logic [31:0] b_type(input logic [12:0] imm,
                                           input logic [4:0] rs2,
                                           input logic [4:0] rs1,
                                           input logic [2:0] funct3,
                                           input logic [6:0] opcode);
        return {imm[12], imm[10:5], rs2, rs1, funct3, imm[4:1], imm[11], opcode};
    endfunction

    function automatic logic [31:0] u_type(input logic [19:0] imm20,
                                           input logic [4:0] rd,
                                           input logic [6:0] opcode);
        return {imm20, rd, opcode};
    endfunction

    localparam logic [31:0] OPC_OP_IMM = 7'b001_0011;
    localparam logic [31:0] OPC_OP     = 7'b011_0011;
    localparam logic [31:0] OPC_LOAD   = 7'b000_0011;
    localparam logic [31:0] OPC_STORE  = 7'b010_0011;
    localparam logic [31:0] OPC_LUI    = 7'b011_0111;
    localparam logic [31:0] OPC_BRANCH = 7'b110_0011;

    localparam int NPROG = 18;
    logic [31:0] prog [0:NPROG-1];

    initial begin
        prog[0]  = i_type(12'd0,  5'd0, 3'b000, 5'd1, OPC_OP_IMM); // addi x1, x0, 0
        prog[1]  = i_type(12'd0,  5'd0, 3'b000, 5'd2, OPC_OP_IMM); // addi x2, x0, 0
        prog[2]  = i_type(12'd0,  5'd0, 3'b000, 5'd3, OPC_OP_IMM); // addi x3, x0, 0
        // loop: (offset +8 from 0x80000)
        prog[3]  = i_type(12'd1,  5'd2, 3'b000, 5'd2, OPC_OP_IMM); // addi x2, x2, 1
        prog[4]  = r_type(7'd0,   5'd2, 5'd3, 3'b000, 5'd3, OPC_OP);// add  x3, x3, x2
        prog[5]  = i_type(12'd100,5'd0, 3'b000, 5'd4, OPC_OP_IMM); // addi x4, x0, 100
        prog[6]  = b_type(-13'sd12, 5'd4, 5'd2, 3'b100, OPC_BRANCH);// blt x2, x4, loop
        prog[7]  = u_type(20'h00001, 5'd5, OPC_LUI);               // lui  x5, 0x1
        prog[8]  = s_type(12'd0,  5'd3, 5'd5, 3'b010, OPC_STORE);  // sw   x3, 0(x5)  -> 5050
        prog[9]  = s_type(12'd4,  5'd2, 5'd5, 3'b010, OPC_STORE);  // sw   x2, 4(x5)  -> 100
        prog[10] = i_type(12'd0,  5'd5, 3'b010, 5'd6, OPC_LOAD);   // lw   x6, 0(x5)  (SDRAM load)
        prog[11] = i_type(12'd1,  5'd6, 3'b000, 5'd6, OPC_OP_IMM); // addi x6, x6, 1  (load-use)
        prog[12] = s_type(12'd8,  5'd6, 5'd5, 3'b010, OPC_STORE);  // sw   x6, 8(x5)  -> 5051
        prog[13] = i_type(12'd8,  5'd5, 3'b010, 5'd7, OPC_LOAD);   // lw   x7, 8(x5)  (read back)
        prog[14] = b_type(13'sd8, 5'd6, 5'd7, 3'b000, OPC_BRANCH); // beq  x7, x6, skip
        prog[15] = i_type(12'd0,  5'd0, 3'b000, 5'd6, OPC_OP_IMM); // addi x6, x0, 0  (must not run)
        prog[16] = s_type(12'd12, 5'd6, 5'd5, 3'b010, OPC_STORE);  // sw   x6, 12(x5) -> 5051
        // spin: (offset 0)
        prog[17] = b_type(13'sd0, 5'd0, 5'd0, 3'b000, OPC_BRANCH); // beq x0, x0, spin
    end

    // ---- checks ------------------------------------------------------------
    int unsigned cycles;
    int unsigned fills;
    bit          ok = 1'b0;

    initial begin
        cycles = 0;
        fills  = 0;
        // Pre-load the program where the stub jumps to, before releasing reset.
        for (int i = 0; i < NPROG; i++)
            sdram.mem[PROG_WORD + i] = prog[i];
        repeat (10) @(posedge clk);
        rst       <= 1'b0;
        app_ready <= 1'b1;

        // Model writes land in sdram.mem, so watch it directly.
        while (cycles < TIMEOUT) begin
            @(posedge clk);
            cycles++;
            if (sdram.mem[3] == 32'd5051) begin
                if (sdram.mem[0] == 32'd5050 && sdram.mem[1] == 32'd100 &&
                    sdram.mem[2] == 32'd5051) begin
                    ok = 1'b1;
                    $display("tb_sdram_fetch: ran %0d cycles, %0d line fills; SDRAM[0..3] = %0d %0d %0d %0d",
                             cycles, fills, sdram.mem[0], sdram.mem[1],
                             sdram.mem[2], sdram.mem[3]);
                    $display("PASS: program executed from SDRAM through the cache");
                end
                break;
            end
        end

        if (!ok) begin
            $display("tb_sdram_fetch: SDRAM[0..3] = %0d %0d %0d %0d, pc=0x%08x after %0d cycles",
                     sdram.mem[0], sdram.mem[1], sdram.mem[2], sdram.mem[3],
                     dut.pc_out, cycles);
            $display("FAIL: program did not run correctly from SDRAM");
        end
        $finish;
    end

    // Count cache line fills for diagnostics (mem_req rising edges).
    logic m_req_q = 1'b0;
    always_ff @(posedge clk) begin
        m_req_q <= m_req;
        if (m_req && !m_req_q) fills <= fills + 1;
    end

endmodule
