// ---------------------------------------------------------------------------
//  tb_bottleneck -- full CPU + GPU + display + cache + arbiter + SDRAM, with
//                   performance counters and a structured end-of-run report
//
//  DUT (same integration as tb_wolf3d.sv):
//    19_CPU/CPU.sv                 multi-cycle RISC-V (FETCH..FETCH_SLOW_WAIT)
//    cpu_mem_adapter               write-through line cache (BUF_WORDS words)
//    cpu_gpu_mmio                  register window + command FIFO
//    gpu.sv                        rectangle / triangle command engine
//    fb_line + vdp_video           real 25.2 MHz display path, reads SDRAM
//    sdram_arb_rr                  display > GPU / CPU / loader round robin
//    sdram_contract_model          SDRAM chip, LAT cycles per burst
//
//  STIMULUS: raycast_test.hex (27_CPU_GPU/sim/bottleneck/raycast_test.c),
//  a synthetic Wolf3D workload: rc_cast DDA for 160 columns, four textured
//  bands per column drawn as GPU rectangles, two scaled sprites, map
//  traversal, and a per-frame integer div/rem.  The program writes a result
//  block to CPU 0x000F_F000 and sets DONE_MAGIC; the testbench polls it.
//
//  COUNTERS: pipeline state histogram, instruction mix, fetch-port and data
//  cache hits/misses/fills/flushes, SDRAM bursts/words/idle/latency, arbiter
//  grants and CPU starvation, GPU command mix and FIFO backpressure, IPC.
//
//  Run with sim/run_bottleneck_sim.sh (builds the hex first).
// ---------------------------------------------------------------------------
`timescale 1ns/1ps

module tb_bottleneck #(
    parameter     BOOT_HEX   = "boot_stub.hex",
    parameter     TEXT_HEX   = "raycast_test.hex",
    parameter int TEXT_WORDS = 4096,
    parameter int BUF_WORDS  = 4,          // cache line, words (1 = no cache)
    parameter int FAST_FETCH = 1,          // instruction fetch through cache
    parameter int CACHE_LINES = 1024,
    parameter int SDRAM_LAT  = 6,          // cycles req -> first data word
    parameter int MAX_CYCLES = 30_000_000, // give up after this many cycles
    parameter int FLUSH_AT   = -1,         // pulse cache flush at this cycle
    parameter int MIN_FRAMES = 1,          // frames the workload must report
    parameter int REPORT_ADDR = 32'h000F_F000
);
    // ---- clocks: 63 MHz system, 25.2 MHz pixel ---------------------------
    logic clk = 1'b0, clk_pix = 1'b0;
    logic rst = 1'b1, rst_pix = 1'b1;
    always #7.937  clk     = ~clk;
    always #19.841 clk_pix = ~clk_pix;

    longint cycles = 0;
    always_ff @(posedge clk) if (!rst) cycles <= cycles + 1;

    localparam logic [31:0] DONE_MAGIC = 32'hB077_1E00;

    // ---- CPU ------------------------------------------------------------
    logic [31:0] cpu_result;
    logic        cpu_uart_wr;
    logic [7:0]  cpu_uart_data;
    logic        cpu_sdram_req, cpu_sdram_ready, cpu_sdram_we, cpu_sdram_done;
    logic [22:0] cpu_sdram_addr;
    logic [31:0] cpu_sdram_wdata;
    logic [3:0]  cpu_sdram_wmask;
    logic [31:0] cpu_sdram_rdata;

    logic [22:0] cpu_fetch_addr;
    logic        cpu_fetch_hit;
    logic [31:0] cpu_fetch_rdata;

    CPU #(.INIT_FILE(BOOT_HEX),
          .FAST_FETCH(FAST_FETCH != 0 && BUF_WORDS > 1),
          .SDRAM_WORD_WRITES(1'b1)) u_cpu (
        .clk(clk), .reset(rst), .result(cpu_result),
        .uart_wr_en(cpu_uart_wr), .uart_wr_data(cpu_uart_data), .uart_busy(1'b0),
        .sdram_mem_req(cpu_sdram_req), .sdram_mem_ready(cpu_sdram_ready),
        .sdram_mem_we(cpu_sdram_we), .sdram_mem_addr(cpu_sdram_addr),
        .sdram_mem_wdata32(cpu_sdram_wdata), .sdram_mem_wmask(cpu_sdram_wmask),
        .sdram_mem_done(cpu_sdram_done), .sdram_mem_rdata(cpu_sdram_rdata),
        .fetch_addr(cpu_fetch_addr), .fetch_hit(cpu_fetch_hit),
        .fetch_rdata(cpu_fetch_rdata),
        .video_fb_base(), .video_enable(), .video_display_valid(1'b1),
        .gpio_input(1'b0)
    );

    // ---- CPU memory path -------------------------------------------------
    logic        c_req, c_we, c_ack, c_rvalid;
    logic [20:0] c_addr;
    logic [31:0] c_wdata;
    logic [3:0]  c_wmask;
    logic [8:0]  c_len;

    logic        mmio_req, mmio_we, mmio_done;
    logic [11:0] mmio_addr;
    logic [7:0]  mmio_wdata;
    logic [31:0] mmio_rdata;
    logic [31:0] mem_rdata32;

    logic        flush;
    assign flush = (FLUSH_AT >= 0) && (cycles == longint'(FLUSH_AT));

    cpu_mem_adapter #(.BUF_WORDS(BUF_WORDS), .CACHE_LINES(CACHE_LINES)) u_mem (
        .clk(clk), .rst(rst), .flush(flush),
        .fetch_addr(cpu_fetch_addr), .fetch_hit(cpu_fetch_hit),
        .fetch_rdata(cpu_fetch_rdata),
        .req(cpu_sdram_req), .req_ready(cpu_sdram_ready), .we(cpu_sdram_we),
        .addr(cpu_sdram_addr), .wdata(cpu_sdram_wdata), .wmask(cpu_sdram_wmask),
        .done(cpu_sdram_done), .rdata(cpu_sdram_rdata),
        .mem_req(c_req), .mem_we(c_we), .mem_addr(c_addr), .mem_wdata(c_wdata),
        .mem_wmask(c_wmask), .mem_len(c_len), .mem_ack(c_ack),
        .mem_rvalid(c_rvalid), .mem_rdata(mem_rdata32),
        .mmio_req(mmio_req), .mmio_we(mmio_we), .mmio_addr(mmio_addr),
        .mmio_wdata(mmio_wdata), .mmio_done(mmio_done), .mmio_rdata(mmio_rdata)
    );

    // ---- UART receiver (real uart_rx_fifo, pin idle) ----------------------
    logic        uart_line = 1'b1;
    logic [7:0]  rx_data;
    logic        rx_valid, rx_pop, rx_overrun;
    logic [15:0] rx_level;

    uart_rx_fifo #(.CLK_HZ(63_000_000), .BAUD(115_200)) u_rx (
        .clk(clk), .rst(rst), .rx(uart_line),
        .data(rx_data), .valid(rx_valid), .pop(rx_pop),
        .overrun(rx_overrun), .level(rx_level)
    );

    // ---- register window --------------------------------------------------
    logic [6:0]  gpu_addr;
    logic [7:0]  gpu_wdata, gpu_rdata;
    logic        gpu_we, gpu_re;
    logic        cmd_valid, cmd_ready;
    logic [31:0] cmd_word;
    logic [7:0]  underflow_count;

    cpu_gpu_mmio u_mmio (
        .clk(clk), .rst(rst),
        .req(mmio_req), .done(mmio_done), .we(mmio_we), .addr(mmio_addr),
        .wdata(mmio_wdata), .rdata(mmio_rdata),
        .gpu_addr(gpu_addr), .gpu_wdata(gpu_wdata), .gpu_we(gpu_we),
        .gpu_re(gpu_re), .gpu_rdata(gpu_rdata),
        .cmd_valid(cmd_valid), .cmd_word(cmd_word), .cmd_ready(cmd_ready),
        .sdram_init_done(1'b1), .pll_locked(1'b1), .app_ready(1'b1),
        .loader_fault(1'b0), .underflow(underflow_count),
        .rx_valid(rx_valid), .rx_pop(rx_pop), .rx_data(rx_data),
        .rx_overrun(rx_overrun), .rx_level(rx_level),
        .ard_rx_pop(), .ard_tx_start(), .ard_tx_data()
    );

    // ---- GPU --------------------------------------------------------------
    logic        b_req, b_we, b_ack, b_rvalid, b_wnext;
    logic [20:0] b_addr;
    logic [31:0] b_wdata;
    logic [3:0]  b_wmask;
    logic [8:0]  b_len;
    logic [12:0] fb_base;
    logic        base_latched;
    logic [15:0] bg_color, bitmap_key;
    logic [5:0]  layer_ctrl;
    logic        mark_req, mark_toggle, line_start;
    logic [7:0]  line_num;

    /* verilator lint_off PINMISSING */
    gpu u_gpu (
        .clk(clk), .rst(rst),
        .addr(gpu_addr), .wdata(gpu_wdata), .we(gpu_we), .re(gpu_re),
        .rdata(gpu_rdata),
        .ext_valid(cmd_valid), .ext_word(cmd_word), .ext_ready(cmd_ready),
        .mem_req(b_req), .mem_we(b_we), .mem_addr(b_addr), .mem_wdata(b_wdata),
        .mem_wmask(b_wmask), .mem_len(b_len), .mem_ack(b_ack),
        .mem_wnext(b_wnext), .mem_rvalid(b_rvalid), .mem_rdata(mem_rdata32),
        .fb_base(fb_base), .base_latched(base_latched), .bg_color(bg_color),
        .layer_ctrl(layer_ctrl), .bitmap_key(bitmap_key), .mark_req(mark_req),
        .line_start(line_start), .line_num(line_num),
        .t3_busy(1'b0), .t3_error(1'b0)
    );
    /* verilator lint_on PINMISSING */

    // ---- display: fb_line + vdp_video -------------------------------------
    logic        fb_req, fb_ack, fb_rvalid;
    logic [20:0] fb_addr;
    logic [8:0]  fb_len;
    logic [10:0] vx;
    logic [9:0]  vy;
    logic [23:0] fb_rgb;
    logic [7:0]  vid_r, vid_g, vid_b;
    logic        vid_de, vid_hs, vid_vs;

    fb_line u_fb_line (
        .clk_sys(clk), .rst_sys(rst), .fb_base(fb_base),
        .base_latched(base_latched), .bg_color(bg_color),
        .layer_ctrl(layer_ctrl[1:0]), .bitmap_key(bitmap_key),
        .mark_req(mark_req), .mark_toggle(mark_toggle),
        .line_start(line_start), .line_num(line_num),
        .mem_req(fb_req), .mem_addr(fb_addr), .mem_len(fb_len),
        .mem_ack(fb_ack), .mem_rvalid(fb_rvalid), .mem_rdata(mem_rdata32),
        .underflow_count(underflow_count),
        .clk_pix(clk_pix), .rst_pix(rst_pix), .x(vx), .y(vy), .rgb(fb_rgb)
    );

    /* verilator lint_off PINMISSING */
    vdp_video u_video (
        .clk_pix(clk_pix), .rst(rst_pix), .freeze(1'b0), .fb_en(1'b1),
        .fb_rgb(fb_rgb), .x(vx), .y(vy),
        .r(vid_r), .g(vid_g), .b(vid_b), .de(vid_de), .hsync(vid_hs),
        .vsync(vid_vs)
    );
    /* verilator lint_on PINMISSING */

    // ---- SDRAM: arbiter + contract model -----------------------------------
    logic        mem_req, mem_we, mem_ack, mem_rvalid, mem_wnext;
    logic [20:0] mem_addr;
    logic [31:0] mem_wdata;
    logic [3:0]  mem_wmask;
    logic [8:0]  mem_len;

    sdram_arb_rr u_arb (
        .clk(clk), .rst(rst),
        .a_req(fb_req), .a_we(1'b0), .a_addr(fb_addr), .a_wdata(32'h0),
        .a_wmask(4'h0), .a_len(fb_len), .a_ack(fb_ack), .a_rvalid(fb_rvalid),
        .a_wnext(),
        .b_req(b_req), .b_we(b_we), .b_addr(b_addr), .b_wdata(b_wdata),
        .b_wmask(b_wmask), .b_len(b_len), .b_ack(b_ack), .b_rvalid(b_rvalid),
        .b_wnext(b_wnext),
        .c_req(c_req), .c_we(c_we), .c_addr(c_addr), .c_wdata(c_wdata),
        .c_wmask(c_wmask), .c_len(c_len), .c_ack(c_ack), .c_rvalid(c_rvalid),
        .c_wnext(),
        .d_req(1'b0), .d_we(1'b0), .d_addr(21'h0), .d_wdata(32'h0),
        .d_wmask(4'h0), .d_len(9'd1), .d_ack(), .d_rvalid(), .d_wnext(),
        .m_req(mem_req), .m_we(mem_we), .m_addr(mem_addr), .m_wdata(mem_wdata),
        .m_wmask(mem_wmask), .m_len(mem_len), .m_ack(mem_ack),
        .m_rvalid(mem_rvalid), .m_wnext(mem_wnext)
    );

    sdram_contract_model #(.LAT(SDRAM_LAT)) u_sdram (
        .clk(clk), .rst(rst), .req(mem_req), .we(mem_we), .addr(mem_addr),
        .wdata(mem_wdata), .wmask(mem_wmask), .len(mem_len), .ack(mem_ack),
        .rvalid(mem_rvalid), .wnext(mem_wnext), .rdata(mem_rdata32)
    );

    // ---- program preload: CPU 0x80000 = SDRAM word 0x1FC00 -----------------
    logic [31:0] preload [0:65535];
    initial begin
        for (int i = 0; i < (1 << 21); i++) u_sdram.mem[i] = 32'h0;
        $readmemh(TEXT_HEX, preload);
        for (int i = 0; i < TEXT_WORDS; i++)
            u_sdram.mem[21'h1_FC00 + i] = preload[i];
    end

    // ---- CPU UART ---------------------------------------------------------
    always_ff @(posedge clk)
        if (!rst && cpu_uart_wr) $write("%c", cpu_uart_data);

    // =======================================================================
    //  PERFORMANCE COUNTERS
    // =======================================================================
    // Program-cache FSM state encoding (18_control_fsm/control_fsm.sv)
    localparam logic [3:0] S_TRAP = 4'd0, S_FETCH = 4'd1, S_DECODE = 4'd2,
                           S_EXECUTE = 4'd3, S_MEMORY = 4'd4,
                           S_WRITEBACK = 4'd5, S_FETCH_WAIT = 4'd6,
                           S_MEMORY_WAIT = 4'd7, S_DIV_WAIT = 4'd8,
                           S_SDRAM_WAIT = 4'd9, S_FETCH_SLOW = 4'd10,
                           S_FETCH_SLOW_WAIT = 4'd11;
    // Data-cache FSM state encoding (cpu_mem_adapter.sv)
    localparam logic [2:0] C_IDLE = 3'd0, C_MMIO = 3'd1, C_MMIO_NEXT = 3'd2,
                           C_LOOK = 3'd3, C_RD = 3'd4, C_WR = 3'd5;
    // Arbiter owner encoding (sdram_arb_rr.sv)
    localparam logic [2:0] OWN_NONE = 3'd0, OWN_A = 3'd1, OWN_B = 3'd2,
                           OWN_C = 3'd3, OWN_D = 3'd4;

    longint st_cycles [0:15];
    longint insn_total;
    longint i_alu_reg, i_alu_imm, i_load, i_store, i_branch, i_jump,
            i_mul, i_div, i_csr, i_lui, i_auipc, i_other, i_illegal;

    longint fetch_hits, fetch_misses, fetch_wait_cycles;
    longint dc_rd_hits, dc_rd_misses, dc_wr_hits, dc_wr_misses;
    longint dc_fills, dc_fill_words, cache_flush_events;

    longint mem_busy_cycles, mem_idle_cycles, mem_lat_cycles;
    longint mem_bursts, mem_rd_bursts, mem_wr_bursts;
    longint mem_rd_words, mem_wr_words;
    longint cli_bursts [0:3];       // a=display, b=GPU, c=CPU, d=loader
    longint cli_grant  [0:3];
    longint cpu_req_cycles, cpu_grant_cycles, cpu_wait_arb, cpu_blocked_other;
    longint cpu_wait_streak, cpu_wait_max;

    longint gpu_words, gpu_heads, gpu_fifo_stall_cycles;
    longint gpu_clear, gpu_rect, gpu_tri, gpu_swap, gpu_line, gpu_upload,
            gpu_other;
    longint gpu_errors;
    longint swaps;

    logic        fetch_lookup_q;
    logic [15:0] gpu_remain;

    integer i;

    always_ff @(posedge clk) begin
        if (rst) begin
            for (i = 0; i < 16; i++) st_cycles[i] <= 0;
            for (i = 0; i < 4; i++) begin cli_bursts[i] <= 0; cli_grant[i] <= 0; end
            insn_total <= 0;
            i_alu_reg <= 0; i_alu_imm <= 0; i_load <= 0; i_store <= 0;
            i_branch <= 0; i_jump <= 0; i_mul <= 0; i_div <= 0; i_csr <= 0;
            i_lui <= 0; i_auipc <= 0; i_other <= 0; i_illegal <= 0;
            fetch_hits <= 0; fetch_misses <= 0; fetch_wait_cycles <= 0;
            dc_rd_hits <= 0; dc_rd_misses <= 0; dc_wr_hits <= 0; dc_wr_misses <= 0;
            dc_fills <= 0; dc_fill_words <= 0; cache_flush_events <= 0;
            mem_busy_cycles <= 0; mem_idle_cycles <= 0; mem_lat_cycles <= 0;
            mem_bursts <= 0; mem_rd_bursts <= 0; mem_wr_bursts <= 0;
            mem_rd_words <= 0; mem_wr_words <= 0;
            cpu_req_cycles <= 0; cpu_grant_cycles <= 0; cpu_wait_arb <= 0;
            cpu_blocked_other <= 0; cpu_wait_streak <= 0; cpu_wait_max <= 0;
            gpu_words <= 0; gpu_heads <= 0; gpu_fifo_stall_cycles <= 0;
            gpu_clear <= 0; gpu_rect <= 0; gpu_tri <= 0; gpu_swap <= 0;
            gpu_line <= 0; gpu_upload <= 0; gpu_other <= 0;
            gpu_errors <= 0; swaps <= 0; gpu_remain <= 0;
            fetch_lookup_q <= 0;
        end else begin
            // ---- pipeline state histogram ---------------------------------
            st_cycles[u_cpu.control_fsm_inst.state] <=
                st_cycles[u_cpu.control_fsm_inst.state] + 1;
            if (u_cpu.control_fsm_inst.state == S_FETCH_WAIT)
                fetch_wait_cycles <= fetch_wait_cycles + 1;

            // ---- instruction mix, one sample per DECODE --------------------
            if (u_cpu.control_fsm_inst.state == S_DECODE) begin
                insn_total <= insn_total + 1;
                if (u_cpu.illegal)                i_illegal <= i_illegal + 1;
                else if (u_cpu.is_csr)            i_csr     <= i_csr + 1;
                else if (u_cpu.is_mult)           i_mul     <= i_mul + 1;
                else if (u_cpu.is_div)            i_div     <= i_div + 1;
                else if (u_cpu.is_alu_reg)        i_alu_reg <= i_alu_reg + 1;
                else if (u_cpu.is_alu_imm)        i_alu_imm <= i_alu_imm + 1;
                else if (u_cpu.load_type  != 3'd0) i_load   <= i_load + 1;
                else if (u_cpu.store_type != 2'd0) i_store  <= i_store + 1;
                else if (u_cpu.branch_type != 3'd0) i_branch<= i_branch + 1;
                else if (u_cpu.jump_type  != 2'd0) i_jump  <= i_jump + 1;
                else if (u_cpu.is_lui)            i_lui     <= i_lui + 1;
                else if (u_cpu.is_auipc)          i_auipc   <= i_auipc + 1;
                else                              i_other   <= i_other + 1;
            end

            // ---- instruction-fetch port (valid when FAST_FETCH) ------------
            fetch_lookup_q <= u_cpu.fetch_lookup;
            if ((BUF_WORDS > 1) && (FAST_FETCH != 0) &&
                (u_cpu.control_fsm_inst.state == S_FETCH_WAIT) && fetch_lookup_q) begin
                if (u_cpu.fetch_hit) fetch_hits   <= fetch_hits + 1;
                else                 fetch_misses <= fetch_misses + 1;
            end

            // ---- data cache ------------------------------------------------
            if (BUF_WORDS > 1) begin
                if (u_mem.state == C_LOOK) begin
                    if (u_mem.hit) dc_rd_hits   <= dc_rd_hits + 1;
                    else           dc_rd_misses <= dc_rd_misses + 1;
                end
                if ((u_mem.state == C_WR) && u_mem.wr_check_q) begin
                    if (u_mem.hit) dc_wr_hits   <= dc_wr_hits + 1;
                    else           dc_wr_misses <= dc_wr_misses + 1;
                end
                if ((u_mem.state == C_RD) && u_mem.use_buf_q && u_mem.mem_ack) begin
                    dc_fills      <= dc_fills + 1;
                    dc_fill_words <= dc_fill_words + longint'(BUF_WORDS);
                end
            end
            if (flush) cache_flush_events <= cache_flush_events + 1;

            // ---- SDRAM contract -------------------------------------------
            if (mem_req) mem_busy_cycles <= mem_busy_cycles + 1;
            else         mem_idle_cycles <= mem_idle_cycles + 1;
            if (u_sdram.st == 3'd1) mem_lat_cycles <= mem_lat_cycles + 1; // M_WAIT
            if (mem_ack) begin
                mem_bursts <= mem_bursts + 1;
                if (mem_we) begin
                    mem_wr_bursts <= mem_wr_bursts + 1;
                    mem_wr_words  <= mem_wr_words + longint'(mem_len);
                end else begin
                    mem_rd_bursts <= mem_rd_bursts + 1;
                    mem_rd_words  <= mem_rd_words + longint'(mem_len);
                end
            end
            if (fb_ack) cli_bursts[0] <= cli_bursts[0] + 1;
            if (b_ack)  cli_bursts[1] <= cli_bursts[1] + 1;
            if (c_ack)  cli_bursts[2] <= cli_bursts[2] + 1;

            case (u_arb.owner)
                OWN_A: cli_grant[0] <= cli_grant[0] + 1;
                OWN_B: cli_grant[1] <= cli_grant[1] + 1;
                OWN_C: cli_grant[2] <= cli_grant[2] + 1;
                OWN_D: cli_grant[3] <= cli_grant[3] + 1;
                default: ;
            endcase

            // ---- CPU arbitration ------------------------------------------
            if (c_req) begin
                cpu_req_cycles <= cpu_req_cycles + 1;
                if (u_arb.owner == OWN_C) begin
                    cpu_grant_cycles <= cpu_grant_cycles + 1;
                    cpu_wait_streak  <= 0;
                end else begin
                    if (u_arb.owner == OWN_NONE)
                        cpu_wait_arb <= cpu_wait_arb + 1;
                    else
                        cpu_blocked_other <= cpu_blocked_other + 1;
                    cpu_wait_streak <= cpu_wait_streak + 1;
                    if (cpu_wait_streak + 1 > cpu_wait_max)
                        cpu_wait_max <= cpu_wait_streak + 1;
                end
            end else begin
                cpu_wait_streak <= 0;
            end

            // ---- GPU command FIFO -----------------------------------------
            if (cmd_valid && !cmd_ready) gpu_fifo_stall_cycles <= gpu_fifo_stall_cycles + 1;
            if (cmd_valid && cmd_ready) begin
                gpu_words <= gpu_words + 1;
                if (gpu_remain != 0) begin
                    gpu_remain <= gpu_remain - 1;
                end else begin
                    gpu_heads <= gpu_heads + 1;
                    case (cmd_word[31:24])
                        8'h01: begin gpu_clear  <= gpu_clear + 1;  gpu_remain <= 0;   end
                        8'h02: begin gpu_rect   <= gpu_rect + 1;   gpu_remain <= 2;   end
                        8'h03: begin gpu_swap   <= gpu_swap + 1;   swaps      <= swaps + 1;
                                     gpu_remain <= 0;                                   end
                        8'h04: begin gpu_upload <= gpu_upload + 1;
                                     gpu_remain <= 16'(cmd_word[23:0]) + 16'd1;          end
                        8'h05: begin gpu_line   <= gpu_line + 1;   gpu_remain <= 1;   end
                        8'h06: begin gpu_line   <= gpu_line + 1;   gpu_remain <= 2;   end
                        8'h20: begin gpu_tri    <= gpu_tri + 1;    gpu_remain <= 3;   end
                        default: begin gpu_other <= gpu_other + 1; gpu_remain <= 0;   end
                    endcase
                end
            end

            // ---- GPU error sticky bit -------------------------------------
            if (gpu_re && (gpu_addr == 7'h40) && u_gpu.rdata[1])
                gpu_errors <= gpu_errors + 1;
        end
    end

    // ---- frame timing (SWAP heads) ----------------------------------------
    longint last_swap_cycle;
    always_ff @(posedge clk) begin
        if (rst) last_swap_cycle <= 0;
        else if (cmd_valid && cmd_ready && (cmd_word == 32'h0300_0000)) begin
            $display("[tb] swap %0d at cycle %0d (%0d cycles since previous)",
                     swaps + 1, cycles,
                     (swaps == 0) ? cycles : cycles - last_swap_cycle);
            last_swap_cycle <= cycles;
        end
    end

    // =======================================================================
    //  END OF RUN + REPORT
    // =======================================================================
    function automatic logic [31:0] rd32(input int unsigned cpu_addr);
        rd32 = u_sdram.mem[21'((cpu_addr - 32'h1000) >> 2)];
    endfunction

    function automatic real pct(input longint x);
        pct = (cycles == 0) ? 0.0 : (100.0 * real'(x) / real'(cycles));
    endfunction

    function automatic real rate(input longint h, input longint n);
        rate = (n == 0) ? 0.0 : (100.0 * real'(h) / real'(n));
    endfunction

    longint run_cycles;
    logic   completed;

    initial begin : run
        repeat (20) @(posedge clk);
        rst     <= 1'b0;
        rst_pix <= 1'b0;
        wait (!rst);
        repeat (20) @(posedge clk);
        $display("[tb] running: BUF_WORDS=%0d FAST_FETCH=%0d SDRAM_LAT=%0d MAX_CYCLES=%0d TEXT_WORDS=%0d",
                 BUF_WORDS, FAST_FETCH, SDRAM_LAT, MAX_CYCLES, TEXT_WORDS);

        while ((rd32(REPORT_ADDR) != DONE_MAGIC) && (cycles < MAX_CYCLES))
            @(posedge clk);

        completed = (rd32(REPORT_ADDR) == DONE_MAGIC);
        repeat (50) @(posedge clk);      // let the last stores settle
        run_cycles = cycles;

        report(completed);
        if (completed) $display("[tb] RESULT: PASS");
        else           $display("[tb] RESULT: FAIL (timeout, no DONE_MAGIC at 0x%08h)", REPORT_ADDR);
        $finish;
    end

    task automatic report(input logic done);
        longint rep_frames, rep_rays, rep_cols, rep_rects, rep_checksum,
                rep_d1, rep_d2, rep_sum, rep_sprites;
        real    ipc, cpi, dur_us;
        longint dc_rd_tot, dc_wr_tot, fetch_tot;

        rep_frames   = longint'(rd32(REPORT_ADDR + 32'h04));
        rep_rays     = longint'(rd32(REPORT_ADDR + 32'h08));
        rep_cols     = longint'(rd32(REPORT_ADDR + 32'h0C));
        rep_rects    = longint'(rd32(REPORT_ADDR + 32'h10));
        rep_checksum = longint'(rd32(REPORT_ADDR + 32'h14));
        rep_d1       = longint'($signed(rd32(REPORT_ADDR + 32'h18)));
        rep_d2       = longint'($signed(rd32(REPORT_ADDR + 32'h1C)));
        rep_sum      = longint'(rd32(REPORT_ADDR + 32'h20));
        rep_sprites  = longint'(rd32(REPORT_ADDR + 32'h24));

        dc_rd_tot = dc_rd_hits + dc_rd_misses;
        dc_wr_tot = dc_wr_hits + dc_wr_misses;
        fetch_tot = fetch_hits + fetch_misses;

        ipc = (run_cycles == 0) ? 0.0 : real'(insn_total) / real'(run_cycles);
        cpi = (insn_total  == 0) ? 0.0 : real'(run_cycles) / real'(insn_total);
        dur_us = real'(run_cycles) / 63.0;   // 63 MHz

        $display("");
        $display("================================================================================");
        $display(" BOTTLENECK REPORT   BUF_WORDS=%0d  FAST_FETCH=%0d  CACHE_LINES=%0d  SDRAM_LAT=%0d",
                 BUF_WORDS, FAST_FETCH, CACHE_LINES, SDRAM_LAT);
        $display("================================================================================");
        $display(" WORKLOAD");
        if (done) $display("   status                : completed");
        else      $display("   status                : TIMEOUT / no result block");
        $display("   cycles                : %0d  (%.1f us @ 63 MHz)", run_cycles, dur_us);
        $display("   frames (SWAP issued)  : %0d", swaps);
        $display("   reported frames/rays  : %0d / %0d", rep_frames, rep_rays);
        $display("   columns / wall rects  : %0d / %0d (GPU heads %0d, incl. sprites)", rep_cols, rep_rects, gpu_rect);
        $display("   sprite rects reported : %0d", rep_sprites);
        $display("   checksum / div avg/rem: 0x%08h / %0d / %0d",
                 rep_checksum, rep_d1, rep_d2);
        $display("   reported pixel sum    : %0d", rep_sum);
        if (done && rep_frames > 0)
            $display("   cycles per frame      : %0d", run_cycles / rep_frames);
        $display("");
        $display(" CPU");
        $display("   instructions (DECODE) : %0d", insn_total);
        $display("   IPC (whole system)    : %.4f", ipc);
        $display("   CPI                   : %.2f", cpi);
        $display("   total stall cycles    : %0d  (%.2f %% of run)",
                 st_cycles[S_FETCH_WAIT] + st_cycles[S_MEMORY_WAIT] +
                 st_cycles[S_DIV_WAIT] + st_cycles[S_SDRAM_WAIT] +
                 st_cycles[S_FETCH_SLOW_WAIT],
                 pct(st_cycles[S_FETCH_WAIT] + st_cycles[S_MEMORY_WAIT] +
                     st_cycles[S_DIV_WAIT] + st_cycles[S_SDRAM_WAIT] +
                     st_cycles[S_FETCH_SLOW_WAIT]));
        $display("");
        $display(" PIPELINE STATE CYCLES                cycles        %%");
        $display("   TRAP                 : %12d   %6.2f", st_cycles[S_TRAP], pct(st_cycles[S_TRAP]));
        $display("   FETCH                : %12d   %6.2f", st_cycles[S_FETCH], pct(st_cycles[S_FETCH]));
        $display("   DECODE               : %12d   %6.2f", st_cycles[S_DECODE], pct(st_cycles[S_DECODE]));
        $display("   EXECUTE              : %12d   %6.2f", st_cycles[S_EXECUTE], pct(st_cycles[S_EXECUTE]));
        $display("   MEMORY               : %12d   %6.2f", st_cycles[S_MEMORY], pct(st_cycles[S_MEMORY]));
        $display("   WRITEBACK            : %12d   %6.2f", st_cycles[S_WRITEBACK], pct(st_cycles[S_WRITEBACK]));
        $display("   FETCH_WAIT           : %12d   %6.2f", st_cycles[S_FETCH_WAIT], pct(st_cycles[S_FETCH_WAIT]));
        $display("   MEMORY_WAIT          : %12d   %6.2f", st_cycles[S_MEMORY_WAIT], pct(st_cycles[S_MEMORY_WAIT]));
        $display("   DIV_WAIT             : %12d   %6.2f", st_cycles[S_DIV_WAIT], pct(st_cycles[S_DIV_WAIT]));
        $display("   SDRAM_WAIT           : %12d   %6.2f", st_cycles[S_SDRAM_WAIT], pct(st_cycles[S_SDRAM_WAIT]));
        $display("   FETCH_SLOW           : %12d   %6.2f", st_cycles[S_FETCH_SLOW], pct(st_cycles[S_FETCH_SLOW]));
        $display("   FETCH_SLOW_WAIT      : %12d   %6.2f", st_cycles[S_FETCH_SLOW_WAIT], pct(st_cycles[S_FETCH_SLOW_WAIT]));
        $display("   stall cycles: FETCH_WAIT %0d | MEMORY_WAIT %0d | DIV_WAIT %0d | SDRAM_WAIT %0d | FETCH_SLOW_WAIT %0d",
                 st_cycles[S_FETCH_WAIT], st_cycles[S_MEMORY_WAIT], st_cycles[S_DIV_WAIT],
                 st_cycles[S_SDRAM_WAIT], st_cycles[S_FETCH_SLOW_WAIT]);
        $display("");
        $display(" INSTRUCTION MIX                     count      %% of insn");
        $display("   ALU reg              : %12d   %6.2f", i_alu_reg, rate(i_alu_reg, insn_total));
        $display("   ALU imm              : %12d   %6.2f", i_alu_imm, rate(i_alu_imm, insn_total));
        $display("   load                 : %12d   %6.2f", i_load, rate(i_load, insn_total));
        $display("   store                : %12d   %6.2f", i_store, rate(i_store, insn_total));
        $display("   branch               : %12d   %6.2f", i_branch, rate(i_branch, insn_total));
        $display("   jump                 : %12d   %6.2f", i_jump, rate(i_jump, insn_total));
        $display("   MUL                  : %12d   %6.2f", i_mul, rate(i_mul, insn_total));
        $display("   DIV                  : %12d   %6.2f", i_div, rate(i_div, insn_total));
        $display("   CSR                  : %12d   %6.2f", i_csr, rate(i_csr, insn_total));
        $display("   LUI                  : %12d   %6.2f", i_lui, rate(i_lui, insn_total));
        $display("   AUIPC                : %12d   %6.2f", i_auipc, rate(i_auipc, insn_total));
        $display("   other                : %12d   %6.2f", i_other, rate(i_other, insn_total));
        $display("   illegal              : %12d", i_illegal);
        $display("");
        if ((BUF_WORDS > 1) && (FAST_FETCH != 0)) begin
            $display(" INSTRUCTION FETCH PORT (cache)      count       rate");
            $display("   lookups              : %12d", fetch_tot);
            $display("   hits                 : %12d   %6.2f %%", fetch_hits, rate(fetch_hits, fetch_tot));
            $display("   misses               : %12d   %6.2f %%", fetch_misses, rate(fetch_misses, fetch_tot));
            $display("   FETCH_WAIT cycles    : %12d   %.2f per lookup",
                     fetch_wait_cycles, (fetch_tot == 0) ? 0.0 : real'(fetch_wait_cycles) / real'(fetch_tot));
        end else begin
            $display(" INSTRUCTION FETCH PORT : n/a (FAST_FETCH=0 or BUF_WORDS=1, fetch goes through SDRAM)");
        end
        $display("");
        if (BUF_WORDS > 1) begin
            $display(" DATA CACHE (write-through)          count       rate");
            $display("   read lookups         : %12d", dc_rd_tot);
            $display("   read hits            : %12d   %6.2f %%", dc_rd_hits, rate(dc_rd_hits, dc_rd_tot));
            $display("   read misses          : %12d   %6.2f %%", dc_rd_misses, rate(dc_rd_misses, dc_rd_tot));
            $display("   write lookups        : %12d", dc_wr_tot);
            $display("   write hits           : %12d   %6.2f %%", dc_wr_hits, rate(dc_wr_hits, dc_wr_tot));
            $display("   write misses         : %12d   %6.2f %%", dc_wr_misses, rate(dc_wr_misses, dc_wr_tot));
            $display("   line fills           : %12d  (%0d words)", dc_fills, dc_fill_words);
            $display("   cache flushes        : %12d", cache_flush_events);
            $display("   fill words / fill    : %0d", (dc_fills == 0) ? 0 : BUF_WORDS);
        end else begin
            $display(" DATA CACHE             : disabled (BUF_WORDS=1, word-at-a-time)");
        end
        $display("");
        $display(" SDRAM / BANDWIDTH                   count       rate");
        $display("   bursts               : %12d", mem_bursts);
        $display("   read bursts / words  : %12d / %0d", mem_rd_bursts, mem_rd_words);
        $display("   write bursts / words : %12d / %0d", mem_wr_bursts, mem_wr_words);
        $display("   data words total     : %0d", mem_rd_words + mem_wr_words);
        $display("   busy cycles          : %12d   %6.2f %%", mem_busy_cycles, pct(mem_busy_cycles));
        $display("   idle cycles          : %12d   %6.2f %%", mem_idle_cycles, pct(mem_idle_cycles));
        $display("   latency wait (M_WAIT): %12d   %6.2f %%", mem_lat_cycles, pct(mem_lat_cycles));
        $display("   effective word rate  : %.3f words/cycle",
                 (run_cycles == 0) ? 0.0 : real'(mem_rd_words + mem_wr_words) / real'(run_cycles));
        $display("");
        $display(" ARBITER                              bursts       grant cycles (%% of run)");
        $display("   a display (fb_line)  : %12d   %12d  (%6.2f %%)", cli_bursts[0], cli_grant[0], pct(cli_grant[0]));
        $display("   b GPU draw engine    : %12d   %12d  (%6.2f %%)", cli_bursts[1], cli_grant[1], pct(cli_grant[1]));
        $display("   c CPU                : %12d   %12d  (%6.2f %%)", cli_bursts[2], cli_grant[2], pct(cli_grant[2]));
        $display("   d loader             : %12d   %12d  (%6.2f %%)", cli_bursts[3], cli_grant[3], pct(cli_grant[3]));
        $display("   no owner / idle      : %12d   %12d  (%6.2f %%)",
                 run_cycles - (cli_grant[0] + cli_grant[1] + cli_grant[2] + cli_grant[3]),
                 run_cycles - (cli_grant[0] + cli_grant[1] + cli_grant[2] + cli_grant[3]),
                 pct(run_cycles - (cli_grant[0] + cli_grant[1] + cli_grant[2] + cli_grant[3])));
        $display("   CPU requests         : %12d", cpu_req_cycles);
        $display("   CPU granted          : %12d  (%6.2f %% of its requests)",
                 cpu_grant_cycles, rate(cpu_grant_cycles, cpu_req_cycles));
        $display("   CPU waiting to arb   : %12d  (%6.2f %% of its requests)",
                 cpu_wait_arb, rate(cpu_wait_arb, cpu_req_cycles));
        $display("   CPU blocked by other : %12d  (%6.2f %% of its requests)",
                 cpu_blocked_other, rate(cpu_blocked_other, cpu_req_cycles));
        $display("   CPU longest wait     : %0d cycles", cpu_wait_max);
        $display("");
        $display(" GPU                                 count");
        $display("   MMIO bytes written   : %0d", gpu_words);
        $display("   commands (heads)     : %0d", gpu_heads);
        $display("     clear              : %0d", gpu_clear);
        $display("     fill_rect          : %0d", gpu_rect);
        $display("     triangle           : %0d", gpu_tri);
        $display("     line/point         : %0d", gpu_line);
        $display("     upload             : %0d", gpu_upload);
        $display("     swap               : %0d", gpu_swap);
        $display("     other              : %0d", gpu_other);
        $display("   FIFO full stalls     : %12d   %6.2f %% of run", gpu_fifo_stall_cycles, pct(gpu_fifo_stall_cycles));
        $display("   GPU error pulses     : %0d", gpu_errors);
        $display("   display underflows   : %0d", underflow_count);
        $display("================================================================================");
        $display(" CSVs:buf=%0d,ff=%0d,lat=%0d,cyc=%0d,insn=%0d,ipc=%.4f,fetch_hit=%.2f,dc_rd_hit=%.2f,dc_wr_hit=%.2f,fills=%0d,sdram_words=%0d,idle=%.2f,cpu_block=%.2f,rect=%0d,gpu_stall=%.2f",
                 BUF_WORDS, FAST_FETCH, SDRAM_LAT, run_cycles, insn_total, ipc,
                 rate(fetch_hits, fetch_tot), rate(dc_rd_hits, dc_rd_tot),
                 rate(dc_wr_hits, dc_wr_tot), dc_fills,
                 mem_rd_words + mem_wr_words, pct(mem_idle_cycles),
                 rate(cpu_blocked_other, cpu_req_cycles), gpu_rect,
                 pct(gpu_fifo_stall_cycles));
        $display("================================================================================");
        if (!done) begin
            $display(" STUCK STATE DUMP");
            $display("   arb owner=%0d m_req=%b m_we=%b m_len=%0d m_ack=%b sdram_st=%0d",
                     u_arb.owner, mem_req, mem_we, mem_len, mem_ack, u_sdram.st);
            $display("   adapter state=%0d c_req=%b c_we=%b c_len=%0d c_ack=%b",
                     u_mem.state, c_req, c_we, c_len, c_ack);
            $display("   cpu state=%0d sdram_req=%b sdram_done=%b", 
                     u_cpu.control_fsm_inst.state, cpu_sdram_req, cpu_sdram_done);
            $display("   gpu: b_req=%b b_we=%b b_len=%0d b_ack=%b b_wnext=%b cmd_valid=%b cmd_ready=%b gpu_st=%0d",
                     b_req, b_we, b_len, b_ack, b_wnext, cmd_valid, cmd_ready, u_gpu.state);
            $display("   disp: fb_req=%b fb_ack=%b fb_rvalid=%b line_start=%b line_num=%0d x=%0d y=%0d",
                     fb_req, fb_ack, fb_rvalid, line_start, line_num, vx, vy);
        end
    endtask
endmodule
