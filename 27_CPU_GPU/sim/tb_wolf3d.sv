// ---------------------------------------------------------------------------
//  tb_wolf3d -- run the real wolf3d image on the real CPU + GPU + display RTL
//
//  DUT: everything in cpu_gpu_top that decides whether the game works, as
//  real RTL:
//    19_CPU/CPU.sv (+ its parts)       boots from the BRAM stub into SDRAM
//    cpu_mem_adapter, cpu_gpu_mmio     memory path and register window
//    uart_rx_fifo                      the PC serial receiver + 512-byte queue
//    gpu.sv + tri_span.sv              command engine (rectangles, triangles)
//    fb_line + vdp_video               the display path, at a real 25.2 MHz
//                                      pixel clock, reading SDRAM through the
//    sdram_arb_rr                      same arbiter as on the board
//  Only replaced: the SDRAM chip (sdram_contract_model from
//  tb_cpu_gpu_path.sv, fixed latency), the PLLs (ideal clocks) and the HDMI
//  serialiser (the picture is taken from vdp_video's RGB/DE outputs, i.e.
//  exactly what dvi_tx would encode).
//
//  STIMULUS: a "controller" in the testbench sends the pad_bridge.py packet
//  stream (0xFF seq fwd strafe turn buttons, 60 a second, 115200 8N1) on the
//  receiver's pin: idle, then walk forward while turning, then hold fire.
//
//  CHECKS (read back from the game_t in SDRAM at the end):
//    frames are drawn and swapped, the GPU never reports an error,
//    the player moved and turned, shots were fired (ammo went down).
//  It also prints the cycle count of every frame (frame rate estimate) and
//  writes the displayed picture of chosen frames as PPM files.
//
//  Run with sim/run_wolf3d_sim.sh.
// ---------------------------------------------------------------------------
`timescale 1ns/1ps

module tb_wolf3d #(
    parameter     BOOT_HEX   = "boot_stub.hex",
    parameter     TEXT_HEX   = "wolf3d.hex",
    parameter int TEXT_WORDS = 4350,
    parameter int GAME_ADDR  = 32'h0008_4410,   // CPU address of `game`
    parameter     OUT_DIR    = ".",
    parameter int RUN_FRAMES = 24
);
    // ---- clocks: 63 MHz system, 25.2 MHz pixel ---------------------------
    logic clk = 1'b0, clk_pix = 1'b0;
    logic rst = 1'b1, rst_pix = 1'b1;
    always #7.937  clk     = ~clk;
    always #19.841 clk_pix = ~clk_pix;

    longint cycles = 0;
    always_ff @(posedge clk) cycles <= cycles + 1;

    // ---- CPU --------------------------------------------------------------
    logic [31:0] cpu_result;
    logic        cpu_uart_wr;
    logic [7:0]  cpu_uart_data;
    logic        cpu_sdram_req, cpu_sdram_ready, cpu_sdram_we, cpu_sdram_done;
    logic [22:0] cpu_sdram_addr;
    logic [31:0] cpu_sdram_wdata;   // a whole store, in its byte lanes
    logic [3:0]  cpu_sdram_wmask;   // the byte lanes it covers
    logic [31:0] cpu_sdram_rdata;

    // direct instruction-fetch port: CPU <-> cache
    logic [22:0] cpu_fetch_addr;
    logic        cpu_fetch_hit;
    logic [31:0] cpu_fetch_rdata;

    CPU #(.INIT_FILE(BOOT_HEX), .FAST_FETCH(1'b1), .SDRAM_WORD_WRITES(1'b1)) u_cpu (
        .clk(clk), .reset(rst), .result(cpu_result),
        .uart_wr_en(cpu_uart_wr), .uart_wr_data(cpu_uart_data), .uart_busy(1'b0),
        .sdram_mem_req(cpu_sdram_req), .sdram_mem_ready(cpu_sdram_ready),
        .sdram_mem_we(cpu_sdram_we), .sdram_mem_addr(cpu_sdram_addr),
        .sdram_mem_wdata32(cpu_sdram_wdata), .sdram_mem_wmask(cpu_sdram_wmask), .sdram_mem_done(cpu_sdram_done),
        .sdram_mem_rdata(cpu_sdram_rdata),
        .fetch_addr(cpu_fetch_addr), .fetch_hit(cpu_fetch_hit), .fetch_rdata(cpu_fetch_rdata),
        .video_fb_base(), .video_enable(), .video_display_valid(1'b1),
        .gpio_input(1'b0)
    );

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

    cpu_mem_adapter #(.BUF_WORDS(4)) u_mem (
        .clk(clk), .rst(rst), .flush(1'b0),
        .fetch_addr(cpu_fetch_addr), .fetch_hit(cpu_fetch_hit), .fetch_rdata(cpu_fetch_rdata),
        .req(cpu_sdram_req), .req_ready(cpu_sdram_ready), .we(cpu_sdram_we),
        .addr(cpu_sdram_addr), .wdata(cpu_sdram_wdata), .wmask(cpu_sdram_wmask), .done(cpu_sdram_done),
        .rdata(cpu_sdram_rdata),
        .mem_req(c_req), .mem_we(c_we), .mem_addr(c_addr), .mem_wdata(c_wdata),
        .mem_wmask(c_wmask), .mem_len(c_len), .mem_ack(c_ack),
        .mem_rvalid(c_rvalid), .mem_rdata(mem_rdata32),
        .mmio_req(mmio_req), .mmio_we(mmio_we), .mmio_addr(mmio_addr),
        .mmio_wdata(mmio_wdata), .mmio_done(mmio_done), .mmio_rdata(mmio_rdata)
    );

    // ---- PC serial receiver (real uart_rx_fifo) -----------------------------
    logic        uart_line = 1'b1;
    logic [7:0]  rx_data;
    logic        rx_valid, rx_pop, rx_overrun;
    logic [15:0] rx_level;

    uart_rx_fifo #(.CLK_HZ(63_000_000), .BAUD(115_200)) u_rx (
        .clk(clk), .rst(rst), .rx(uart_line),
        .data(rx_data), .valid(rx_valid), .pop(rx_pop),
        .overrun(rx_overrun), .level(rx_level)
    );

    // ---- register window ----------------------------------------------------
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

    // ---- GPU ------------------------------------------------------------------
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
        .addr(gpu_addr), .wdata(gpu_wdata), .we(gpu_we), .re(gpu_re), .rdata(gpu_rdata),
        .ext_valid(cmd_valid), .ext_word(cmd_word), .ext_ready(cmd_ready),
        .mem_req(b_req), .mem_we(b_we), .mem_addr(b_addr), .mem_wdata(b_wdata),
        .mem_wmask(b_wmask), .mem_len(b_len), .mem_ack(b_ack), .mem_wnext(b_wnext),
        .mem_rvalid(b_rvalid), .mem_rdata(mem_rdata32),
        .fb_base(fb_base), .base_latched(base_latched), .bg_color(bg_color),
        .layer_ctrl(layer_ctrl), .bitmap_key(bitmap_key), .mark_req(mark_req),
        .line_start(line_start), .line_num(line_num),
        .t3_busy(1'b0), .t3_error(1'b0)
    );
    /* verilator lint_on PINMISSING */

    // ---- display: fb_line + vdp_video -----------------------------------------
    logic        fb_req, fb_ack, fb_rvalid;
    logic [20:0] fb_addr;
    logic [8:0]  fb_len;
    logic [10:0] vx;
    logic [9:0]  vy;
    logic [23:0] fb_rgb;
    logic [7:0]  vid_r, vid_g, vid_b;
    logic        vid_de, vid_hs, vid_vs;

    fb_line u_fb_line (
        .clk_sys(clk), .rst_sys(rst), .fb_base(fb_base), .base_latched(base_latched),
        .bg_color(bg_color), .layer_ctrl(layer_ctrl[1:0]), .bitmap_key(bitmap_key),
        .mark_req(mark_req), .mark_toggle(mark_toggle),
        .line_start(line_start), .line_num(line_num),
        .mem_req(fb_req), .mem_addr(fb_addr), .mem_len(fb_len), .mem_ack(fb_ack),
        .mem_rvalid(fb_rvalid), .mem_rdata(mem_rdata32),
        .underflow_count(underflow_count),
        .clk_pix(clk_pix), .rst_pix(rst_pix), .x(vx), .y(vy), .rgb(fb_rgb)
    );

    /* verilator lint_off PINMISSING */
    vdp_video u_video (
        .clk_pix(clk_pix), .rst(rst_pix), .freeze(1'b0), .fb_en(1'b1),
        .fb_rgb(fb_rgb), .x(vx), .y(vy),
        .r(vid_r), .g(vid_g), .b(vid_b), .de(vid_de), .hsync(vid_hs), .vsync(vid_vs)
    );
    /* verilator lint_on PINMISSING */

    // ---- SDRAM: arbiter + contract model ----------------------------------------
    logic        mem_req, mem_we, mem_ack, mem_rvalid, mem_wnext;
    logic [20:0] mem_addr;
    logic [31:0] mem_wdata;
    logic [3:0]  mem_wmask;
    logic [8:0]  mem_len;

    sdram_arb_rr u_arb (
        .clk(clk), .rst(rst),
        .a_req(fb_req), .a_we(1'b0), .a_addr(fb_addr), .a_wdata(32'h0), .a_wmask(4'h0),
        .a_len(fb_len), .a_ack(fb_ack), .a_rvalid(fb_rvalid), .a_wnext(),
        .b_req(b_req), .b_we(b_we), .b_addr(b_addr), .b_wdata(b_wdata), .b_wmask(b_wmask),
        .b_len(b_len), .b_ack(b_ack), .b_rvalid(b_rvalid), .b_wnext(b_wnext),
        .c_req(c_req), .c_we(c_we), .c_addr(c_addr), .c_wdata(c_wdata), .c_wmask(c_wmask),
        .c_len(c_len), .c_ack(c_ack), .c_rvalid(c_rvalid), .c_wnext(),
        .d_req(1'b0), .d_we(1'b0), .d_addr(21'h0), .d_wdata(32'h0), .d_wmask(4'h0),
        .d_len(9'd1), .d_ack(), .d_rvalid(), .d_wnext(),
        .m_req(mem_req), .m_we(mem_we), .m_addr(mem_addr), .m_wdata(mem_wdata),
        .m_wmask(mem_wmask), .m_len(mem_len), .m_ack(mem_ack), .m_rvalid(mem_rvalid),
        .m_wnext(mem_wnext)
    );

    sdram_contract_model u_sdram (
        .clk(clk), .rst(rst), .req(mem_req), .we(mem_we), .addr(mem_addr),
        .wdata(mem_wdata), .wmask(mem_wmask), .len(mem_len), .ack(mem_ack),
        .rvalid(mem_rvalid), .wnext(mem_wnext), .rdata(mem_rdata32)
    );

    // ---- program preload: CPU 0x80000 = SDRAM word 0x1FC00 ------------------------
    logic [31:0] preload [0:65535];
    initial begin
        for (int i = 0; i < (1 << 21); i++) u_sdram.mem[i] = 32'h0;
        $readmemh(TEXT_HEX, preload);
        for (int i = 0; i < TEXT_WORDS; i++)
            u_sdram.mem[21'h1_FC00 + i] = preload[i];
    end

    // ---- CPU UART: print what the program says -------------------------------------
    always_ff @(posedge clk)
        if (!rst && cpu_uart_wr) $write("%c", cpu_uart_data);

    // ---- frames: count SWAP commands as the GPU executes them --------------------
    // (a SWAP head word is op 0x03 in [31:24]; count FIFO entries of that word)
    integer frames = 0, gpu_errors = 0;
    longint last_swap = 0;
    always_ff @(posedge clk) begin
        if (!rst && cmd_valid && cmd_ready && cmd_word == 32'h0300_0000) begin
            frames <= frames + 1;
            if (frames > 0)
                $display("[tb] frame %0d: %0d cycles = %.1f ms (%.1f fps)", frames,
                         cycles - last_swap, (cycles - last_swap) / 63000.0,
                         63.0e6 / (cycles - last_swap));
            last_swap <= cycles;
        end
        if (!rst && u_gpu.rdata[1] && gpu_re && gpu_addr == 7'h40)
            gpu_errors <= gpu_errors + 1;
    end

    // ---- controller: pad_bridge packets on the serial pin ----------------------------
    localparam int BIT_CLKS = 547;      // 63 MHz / 115200

    task automatic send_byte(input logic [7:0] b);
        uart_line = 1'b0;                          // start bit
        repeat (BIT_CLKS) @(posedge clk);
        for (int i = 0; i < 8; i++) begin
            uart_line = b[i];
            repeat (BIT_CLKS) @(posedge clk);
        end
        uart_line = 1'b1;                          // stop bit
        repeat (BIT_CLKS) @(posedge clk);
    endtask

    integer phase = 0;                             // 0 idle, 1 walk+turn, 2 fire
    initial begin : controller
        longint t0;
        int fwd, turn, btn, seq;

        wait (!rst);
        wait (frames >= 2);
        t0 = cycles;
        forever begin
            seq  = int'(((cycles - t0) * 60) / 63_000_000) % 255;
            fwd  = (phase == 1) ? 254 : 127;
            turn = (phase == 1) ? 190 : 127;
            btn  = (phase == 2) ? 1 : 0;
            send_byte(8'hFF);
            send_byte(8'(seq));
            send_byte(8'(fwd));
            send_byte(8'd127);
            send_byte(8'(turn));
            send_byte(8'(btn));
            // 60 packets a second: one every 1_050_000 cycles, minus the 6 bytes sent
            repeat (1_050_000 - 6 * 10 * BIT_CLKS) @(posedge clk);
        end
    end

    // ---- picture capture: the displayed 640x480 frame, at the pixel clock --------------
    integer cap_fd = 0, cap_x = 0, cap_y = 0, want_capture = 0, captured = 0;
    logic   de_q = 1'b0, vs_q = 1'b0;
    string  cap_name;

    always_ff @(posedge clk_pix) begin
        de_q <= vid_de;
        vs_q <= vid_vs;
        if (vid_vs && !vs_q) begin                 // new frame starts
            if (cap_fd != 0) begin
                $fclose(cap_fd);
                cap_fd = 0;
                captured = captured + 1;
            end
            if (want_capture != 0) begin
                cap_name = $sformatf("%s/frame_%02d.ppm", OUT_DIR, frames);
                cap_fd = $fopen(cap_name, "wb");
                $fwrite(cap_fd, "P6\n640 480\n255\n");
                want_capture = 0;
            end
            cap_x = 0;
            cap_y = 0;
        end
        if (vid_de && cap_fd != 0)
            $fwrite(cap_fd, "%c%c%c", vid_r, vid_g, vid_b);
    end

    // ---- read the game state back from SDRAM --------------------------------------------
    function automatic logic [31:0] rd32(input int cpu_addr);
        return u_sdram.mem[21'((cpu_addr - 32'h1000) >> 2)];
    endfunction
    function automatic int rd16s(input int cpu_addr);
        logic [31:0] w = rd32(cpu_addr & ~3);
        logic [15:0] h = (cpu_addr & 2) ? w[31:16] : w[15:0];
        return int'($signed(h));
    endfunction
    function automatic int rd8(input int cpu_addr);
        logic [31:0] w = rd32(cpu_addr & ~3);
        return int'(w[8 * (cpu_addr & 3) +: 8]);
    endfunction

    // offsets of game_t on RV32 (see run_wolf3d_sim.sh, from offsetof)
    localparam int O_X = 0, O_Y = 4, O_ANGLE = 8, O_HEALTH = 16, O_AMMO = 18,
                   O_KILLS = 24, O_STATE = 26, O_TICKS = 44;

    task automatic show_state(input string tag);
        $display("[tb] %s: pos (%.2f, %.2f) angle %0d health %0d ammo %0d kills %0d state %0d ticks %0d",
                 tag, $signed(rd32(GAME_ADDR + O_X)) / 65536.0,
                 $signed(rd32(GAME_ADDR + O_Y)) / 65536.0,
                 rd16s(GAME_ADDR + O_ANGLE) & 1023, rd16s(GAME_ADDR + O_HEALTH),
                 rd16s(GAME_ADDR + O_AMMO), rd8(GAME_ADDR + O_KILLS),
                 rd8(GAME_ADDR + O_STATE), rd32(GAME_ADDR + O_TICKS));
    endtask

    // ---- the run ------------------------------------------------------------------------
    int x0, y0, a0, ammo0, x1, y1, a1, ammo1, ticks0;
    initial begin
        repeat (20) @(posedge clk);
        rst = 1'b0;
        repeat (5) @(posedge clk_pix);
        rst_pix = 1'b0;

        wait (frames >= 3);
        want_capture = 1;                          // the start screen
        show_state("start");
        x0 = rd32(GAME_ADDR + O_X); y0 = rd32(GAME_ADDR + O_Y);
        a0 = rd16s(GAME_ADDR + O_ANGLE); ammo0 = rd16s(GAME_ADDR + O_AMMO);
        ticks0 = rd32(GAME_ADDR + O_TICKS);

        phase = 1;                                 // walk forward while turning right
        wait (frames >= 3 + RUN_FRAMES / 2);
        want_capture = 1;
        show_state("after walking");
        x1 = rd32(GAME_ADDR + O_X); y1 = rd32(GAME_ADDR + O_Y);
        a1 = rd16s(GAME_ADDR + O_ANGLE);

        phase = 2;                                 // stand still, hold fire
        wait (frames >= 3 + RUN_FRAMES);
        want_capture = 1;
        wait (frames >= 4 + RUN_FRAMES);
        repeat (10) @(posedge clk);
        show_state("after firing");
        ammo1 = rd16s(GAME_ADDR + O_AMMO);

        if (gpu_errors != 0)
            $fatal(1, "GPU reported %0d error(s)", gpu_errors);
        if (rx_overrun)
            $fatal(1, "serial receive queue overran");
        if (x1 == x0 && y1 == y0)
            $fatal(1, "player did not move with the stick pushed forward");
        if (a1 == a0)
            $fatal(1, "player did not turn with the stick pushed right");
        if (ammo1 >= ammo0)
            $fatal(1, "holding fire did not fire (ammo %0d -> %0d)", ammo0, ammo1);
        $display("[tb] %0d frames, %0d pictures captured, underflows %0d",
                 frames, captured, underflow_count);
        $display("[tb] PASS");
        $finish;
    end

    initial begin
        #2_000_000_000;                            // 2 s of simulated time
        show_state("TIMEOUT");
        $fatal(1, "timeout: %0d frames", frames);
    end
endmodule
