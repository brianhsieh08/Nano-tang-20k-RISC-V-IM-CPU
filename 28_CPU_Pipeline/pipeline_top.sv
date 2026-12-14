// ============================================================================
//  pipeline_top.sv -- Tang Nano 20K board top for the 5-stage pipelined CPU
//                     (28_CPU_Pipeline/cpu_pipeline.sv), SDRAM-loaded
// ----------------------------------------------------------------------------
//  Same boot flow as 27_CPU_GPU/cpu_gpu_top.sv, without the GPU (the display
//  chain is the same fb_line -> vdp_video -> dvi_tx the GPU top uses):
//    * The internal BRAM holds only a one-instruction jump stub
//      (boot_stub.hex: jal x0, 0x0008_0000).
//    * The CPU is held in reset until program_loader has received an image
//      over UART (115200 baud), verified it, and written it into SDRAM
//      starting at 0x0008_0000. The loader then replies 'K' and releases the
//      CPU.
//    * The CPU fetches instructions from SDRAM through the cache in
//      cpu_mem_adapter: a hit is served in one cycle on the fetch port
//      (fetch_addr / fetch_hit / fetch_rdata); a miss makes the CPU rewind
//      its fetch PC and request a line fill on its normal SDRAM port.
//    * There is one SDRAM controller (sdram_ctrl, 63 MHz, 4-client
//      round-robin arbiter). Client a = display scanout (fb_line, reading a
//      320x240 bitmap framebuffer), client c = CPU (cache line fills + data),
//      client d = program loader, client b idle (reserved for the GPU).
//
//  USAGE (same as project 27):
//    1. Build:   bash 28_CPU_Pipeline/CPU_pipeline_build.sh
//    2. Flash:   openFPGALoader -b tangnano20k 28_CPU_Pipeline/build/pipeline.fs
//    3. Load app: python3 27_CPU_GPU/tools/send_program.py app.hex -p /dev/cu.usbserial-XXXX
//  The app no longer has to fit in 4 KiB and no rebuild is needed to change it.
// ============================================================================

module pipeline_top #(
    // 4 KiB BRAM now holds only the jump stub into SDRAM (0x0008_0000).
    // Resolved relative to the tool's working directory (repository root).
    parameter INIT_FILE = "28_CPU_Pipeline/boot_stub.hex",
    parameter logic [31:0] RESET_MTVEC = 32'h0000_0100,
    parameter int  BUF_WORDS = 4,            // 1 disables the read-ahead line
    parameter logic HOLD_CPU_UNTIL_LOADED = 1'b1
) (
    input  wire        clk,        // 27 MHz oscillator
    input  wire        btn_s1,     // S1: system reset (active high)
    input  wire        button_n,   // user button -> CPU GPIO (active low)
    output wire        uart_tx,    // 115200 baud
    input  wire        uart_rx,
    output wire [5:0]  led,        // active low

    // HDMI / DVI output (640x480@60, 25.2 MHz pixel clock)
    output logic        tmds_clk_p,
    output logic        tmds_clk_n,
    output logic [2:0]  tmds_d_p,
    output logic [2:0]  tmds_d_n,

    // SDRAM (in-package, 64 Mbit)
    output wire        O_sdram_clk,
    output wire        O_sdram_cke,
    output wire        O_sdram_cs_n,
    output wire        O_sdram_ras_n,
    output wire        O_sdram_cas_n,
    output wire        O_sdram_wen_n,
    output wire [1:0]  O_sdram_ba,
    output wire [10:0] O_sdram_addr,
    output wire [3:0]  O_sdram_dqm,
    inout  wire [31:0] IO_sdram_dq
);

    // ======================================================================
    // 1. Clocks and reset
    // ======================================================================
    logic clk_sys;
    logic clk_pix, clk_ser, clk_sdram;
    logic rst_sys, rst_pix;
    logic pll_locked;

    logic [31:0] mem_rdata32;      // read data broadcast by sdram_ctrl
    logic        sdram_init_done;  // sdram_ctrl power-on init finished

    cpu_gpu_clocks u_clocks (
        .clk_27m   (clk),
        .rst_req   (btn_s1),
        .clk_sys   (clk_sys),
        .clk_pix   (clk_pix),
        .clk_ser   (clk_ser),
        .clk_sdram (clk_sdram),
        .rst_sys   (rst_sys),
        .rst_pix   (rst_pix),
        .pll_locked(pll_locked)
    );

    // ======================================================================
    // 2. Loader interface, CPU and its peripherals
    // ======================================================================
    logic        app_ready;          // image verified, CPU may start
    logic        loader_fault;
    logic        loader_tx_pending;
    logic        loader_tx_start;
    logic [7:0]  loader_tx_data;
    logic        loader_rx_pop;

    // The CPU sits in synchronous reset until an image has been verified;
    // then it is released, fetches the BRAM stub, and jumps to 0x0008_0000.
    logic        cpu_reset;
    assign cpu_reset = rst_sys | (HOLD_CPU_UNTIL_LOADED && !app_ready);

    logic [31:0] cpu_result;
    logic        cpu_uart_wr;
    logic [7:0]  cpu_uart_data;
    logic        uart_busy;

    logic        cpu_sdram_req;
    logic        cpu_sdram_ready;
    logic        cpu_sdram_we;
    logic [22:0] cpu_sdram_addr;
    logic [31:0] cpu_sdram_wdata;   // whole store, in byte lanes
    logic [3:0]  cpu_sdram_wmask;
    logic        cpu_sdram_done;
    logic [31:0] cpu_sdram_rdata;

    // Legacy display MMIO (cpu_pipeline decodes it): 0x1000_0010 = framebuffer
    // base (byte address, 1 KiB aligned), 0x1000_0014 bit0 = enable.
    logic [31:0] cpu_video_fb_base;
    logic        cpu_video_enable;

    logic        button_pressed;

    // direct instruction-fetch port: CPU <-> cache
    logic [22:0] cpu_fetch_addr;
    logic        cpu_fetch_hit;
    logic [31:0] cpu_fetch_rdata;

    CPU_pipeline #(
        .INIT_FILE       (INIT_FILE),
        .RESET_MTVEC     (RESET_MTVEC),
        .FAST_FETCH      (1'b1),
        .SDRAM_WORD_WRITES(1'b1)     // a store is one SDRAM write
    ) u_cpu (
        .clk          (clk_sys),
        .reset        (cpu_reset),
        .result       (cpu_result),
        .uart_wr_en   (cpu_uart_wr),
        .uart_wr_data (cpu_uart_data),
        .uart_busy    (uart_busy | loader_tx_pending),
        .sdram_mem_req   (cpu_sdram_req),
        .sdram_mem_ready (cpu_sdram_ready),
        .sdram_mem_we    (cpu_sdram_we),
        .sdram_mem_addr  (cpu_sdram_addr),
        .sdram_mem_wdata (),         // byte-at-a-time form, not used
        .sdram_mem_wdata32(cpu_sdram_wdata),
        .sdram_mem_wmask (cpu_sdram_wmask),
        .sdram_mem_done  (cpu_sdram_done),
        .sdram_mem_rdata (cpu_sdram_rdata),
        .fetch_addr      (cpu_fetch_addr),
        .fetch_hit       (cpu_fetch_hit),
        .fetch_rdata     (cpu_fetch_rdata),
        .video_fb_base   (cpu_video_fb_base),
        .video_enable    (cpu_video_enable),
        .video_display_valid(1'b1),
        .gpio_input      (button_pressed)
    );

    // Shared UART transmitter: loader reply first, then CPU output.
    logic        uart_start;
    logic [7:0]  uart_data;

    assign uart_start = loader_tx_pending ? loader_tx_start
                                          : (cpu_uart_wr && !uart_busy);
    assign uart_data  = loader_tx_pending ? loader_tx_data : cpu_uart_data;

    uart_transmitter #(
        .CLK_HZ (63_000_000),
        .BAUD   (115_200)
    ) u_uart_tx (
        .clk    (clk_sys),
        .rst    (rst_sys),
        .data_in(uart_data),
        .start  (uart_start),
        .tx     (uart_tx),
        .busy   (uart_busy)
    );

    button_input #(
        .DEBOUNCE_CYCLES(630_000)
    ) u_button (
        .clk           (clk_sys),
        .reset         (rst_sys),
        .button_n      (button_n),
        .button_pressed(button_pressed)
    );

    // ======================================================================
    // 3. UART receiver (program download)
    // ======================================================================
    logic [7:0]  uart_rx_data;
    logic        uart_rx_valid;
    logic        uart_rx_pop;
    logic        uart_rx_overrun;
    logic [15:0] uart_rx_level;

    uart_rx_fifo #(
        .CLK_HZ(63_000_000),
        .BAUD  (115_200)
    ) u_uart_rx (
        .clk     (clk_sys),
        .rst     (rst_sys),
        .rx      (uart_rx),
        .data    (uart_rx_data),
        .valid   (uart_rx_valid),
        .pop     (uart_rx_pop),
        .overrun (uart_rx_overrun),
        .level   (uart_rx_level)
    );

    // ======================================================================
    // 3b. Program loader: UART image -> SDRAM client "d" -> CPU release
    // ======================================================================
    logic        ldr_req, ldr_we, ldr_ack;
    logic [20:0] ldr_addr;
    logic [31:0] ldr_wdata;
    logic [3:0]  ldr_wmask;
    logic [8:0]  ldr_len;

    program_loader u_loader (
        .clk            (clk_sys),
        .rst            (rst_sys),
        .rx_data        (uart_rx_data),
        .rx_valid       (uart_rx_valid),
        .rx_pop         (loader_rx_pop),
        .tx_start       (loader_tx_start),
        .tx_data        (loader_tx_data),
        .tx_busy        (uart_busy),
        .tx_pending     (loader_tx_pending),
        .mem_req        (ldr_req),
        .mem_we         (ldr_we),
        .mem_addr       (ldr_addr),
        .mem_wdata      (ldr_wdata),
        .mem_wmask      (ldr_wmask),
        .mem_len        (ldr_len),
        .mem_ack        (ldr_ack),
        .app_ready      (app_ready),
        .fault          (loader_fault)
    );

    assign uart_rx_pop = loader_rx_pop;

    // ======================================================================
    // 4. CPU memory path: cache adapter -> SDRAM client "c"
    // ======================================================================
    logic        c_req;
    logic        c_we;
    logic [20:0] c_addr;
    logic [31:0] c_wdata;
    logic [3:0]  c_wmask;
    logic [8:0]  c_len;
    logic        c_ack;
    logic        c_rvalid;

    // No MMIO register window in this top: the CPU's own MMIO (UART / GPIO /
    // legacy display) is handled inside cpu_pipeline, so the adapter's mmio
    // port is a zero-wait stub.
    logic        mmio_req, mmio_we;
    logic [11:0] mmio_addr;
    logic [7:0]  mmio_wdata;

    /* verilator lint_off UNUSEDSIGNAL */
    logic [31:0] mmio_rdata_unused;
    /* verilator lint_on UNUSEDSIGNAL */

    cpu_mem_adapter #(
        .BUF_WORDS(BUF_WORDS)
    ) u_mem (
        .clk        (clk_sys),
        .rst        (rst_sys),
        .flush      (cpu_reset),   // empty the cache while a program is loaded
        .fetch_addr  (cpu_fetch_addr),
        .fetch_hit   (cpu_fetch_hit),
        .fetch_rdata (cpu_fetch_rdata),
        .req        (cpu_sdram_req),
        .req_ready  (cpu_sdram_ready),
        .we         (cpu_sdram_we),
        .addr       (cpu_sdram_addr),
        .wdata      (cpu_sdram_wdata),
        .wmask      (cpu_sdram_wmask),
        .done       (cpu_sdram_done),
        .rdata      (cpu_sdram_rdata),
        .mem_req    (c_req),
        .mem_we     (c_we),
        .mem_addr   (c_addr),
        .mem_wdata  (c_wdata),
        .mem_wmask  (c_wmask),
        .mem_len    (c_len),
        .mem_ack    (c_ack),
        .mem_rvalid (c_rvalid),
        .mem_rdata  (mem_rdata32),
        .mmio_req   (mmio_req),
        .mmio_we    (mmio_we),
        .mmio_addr  (mmio_addr),
        .mmio_wdata (mmio_wdata),
        .mmio_done  (1'b1),
        .mmio_rdata (mmio_rdata_unused)
    );

    // ======================================================================
    // 4c. Display: fb_line (bitmap layer) -> vdp_video timing -> dvi_tx
    //     Same chain as 27_CPU_GPU/cpu_gpu_top.sv, driven by the CPU's legacy
    //     display MMIO instead of the GPU registers. The framebuffer is a
    //     320x240 16-bit (RGB565-ish) chunky bitmap in SDRAM, doubled to
    //     640x480@60 on the HDMI port; SDRAM reads go out on client "a".
    // ======================================================================
    logic        fb_req;
    logic [20:0] fb_addr;
    logic [8:0]  fb_len;
    logic        fb_ack;
    logic        fb_rvalid;
    logic        mark_toggle_unused;

    logic [10:0] vx;
    logic [9:0]  vy;
    logic [23:0] fb_rgb;
    logic [7:0]  vid_r, vid_g, vid_b;
    logic        vid_de, vid_hs, vid_vs;

    // cpu_video_fb_base is a byte address in the CPU's SDRAM window
    // (0x1000 .. 0x7EBE80). fb_line wants 256-word units from word 0.
    logic        video_base_valid;
    logic [31:0] disp_base_bytes;
    logic [12:0] disp_fb_base;
    assign video_base_valid = (cpu_video_fb_base >= 32'h0000_1000) &&
                              (cpu_video_fb_base <= 32'h007E_BC00) &&
                              (cpu_video_fb_base[9:0] == 10'd0);
    assign disp_base_bytes = cpu_video_fb_base - 32'h0000_1000;
    assign disp_fb_base    = video_base_valid ? disp_base_bytes[22:10] : 13'd0;

    fb_line u_fb_line (
        .clk_sys        (clk_sys),
        .rst_sys        (rst_sys),
        .fb_base        (disp_fb_base),
        .base_latched   (),
        .bg_color       (16'h0000),
        .layer_ctrl     (cpu_video_enable ? 2'b01 : 2'b00),   // bitmap on/off
        .bitmap_key     (16'h0000),
        .mark_req       (1'b0),
        .mark_toggle    (mark_toggle_unused),
        .line_start     (),
        .line_num       (),
        .mem_req        (fb_req),
        .mem_addr       (fb_addr),
        .mem_len        (fb_len),
        .mem_ack        (fb_ack),
        .mem_rvalid     (fb_rvalid),
        .mem_rdata      (mem_rdata32),
        .underflow_count(),
        .clk_pix        (clk_pix),
        .rst_pix        (rst_pix),
        .x              (vx),
        .y              (vy),
        .rgb            (fb_rgb)
    );

    /* verilator lint_off PINMISSING */
    vdp_video u_video (
        .clk_pix (clk_pix),
        .rst     (rst_pix),
        .freeze  (1'b0),
        .fb_en   (1'b1),
        .fb_rgb  (fb_rgb),
        .x       (vx),
        .y       (vy),
        .r       (vid_r),
        .g       (vid_g),
        .b       (vid_b),
        .de      (vid_de),
        .hsync   (vid_hs),
        .vsync   (vid_vs)
    );
    /* verilator lint_on PINMISSING */

    dvi_tx u_dvi (
        .clk_pix   (clk_pix),
        .clk_ser   (clk_ser),
        .rst       (rst_pix),
        .r         (vid_r),
        .g         (vid_g),
        .b         (vid_b),
        .de        (vid_de),
        .hsync     (vid_hs),
        .vsync     (vid_vs),
        .tmds_clk_p(tmds_clk_p),
        .tmds_clk_n(tmds_clk_n),
        .tmds_d_p  (tmds_d_p),
        .tmds_d_n  (tmds_d_n)
    );

    // ======================================================================
    // 5. SDRAM: display (a) + loader (d) + CPU (c) -> 63 MHz controller (b idle)
    // ======================================================================
    logic        mem_req, mem_we, mem_ack, mem_rvalid, mem_wnext;
    logic [20:0] mem_addr;
    logic [31:0] mem_wdata;
    logic [3:0]  mem_wmask;
    logic [8:0]  mem_len;

    logic [31:0] sdram_dq_out;
    logic        sdram_dq_oe;

    /* verilator lint_off PINMISSING */
    sdram_arb_rr u_arb (
        .clk     (clk_sys),
        .rst     (rst_sys),
        .a_req   (fb_req),
        .a_we    (1'b0),
        .a_addr  (fb_addr),
        .a_wdata (32'd0),
        .a_wmask (4'd0),
        .a_len   (fb_len),
        .a_ack   (fb_ack),
        .a_rvalid(fb_rvalid),
        .a_wnext (),
        .b_req   (1'b0),
        .b_we    (1'b0),
        .b_addr  (21'd0),
        .b_wdata (32'd0),
        .b_wmask (4'd0),
        .b_len   (9'd0),
        .b_ack   (),
        .b_rvalid(),
        .b_wnext (),
        .c_req   (c_req),
        .c_we    (c_we),
        .c_addr  (c_addr),
        .c_wdata (c_wdata),
        .c_wmask (c_wmask),
        .c_len   (c_len),
        .c_ack   (c_ack),
        .c_rvalid(c_rvalid),
        .c_wnext (),
        .d_req   (ldr_req),
        .d_we    (ldr_we),
        .d_addr  (ldr_addr),
        .d_wdata (ldr_wdata),
        .d_wmask (ldr_wmask),
        .d_len   (ldr_len),
        .d_ack   (ldr_ack),
        .d_rvalid(),
        .d_wnext (),
        .m_req   (mem_req),
        .m_we    (mem_we),
        .m_addr  (mem_addr),
        .m_wdata (mem_wdata),
        .m_wmask (mem_wmask),
        .m_len   (mem_len),
        .m_ack   (mem_ack),
        .m_rvalid(mem_rvalid),
        .m_wnext (mem_wnext)
    );
    /* verilator lint_on PINMISSING */

    sdram_ctrl #(
        .CLK_HZ(63_000_000)
    ) u_sdram (
        .clk        (clk_sys),
        .rst        (rst_sys),
        .req        (mem_req),
        .we         (mem_we),
        .addr       (mem_addr),
        .wdata      (mem_wdata),
        .wmask      (mem_wmask),
        .len        (mem_len),
        .wnext      (mem_wnext),
        .ack        (mem_ack),
        .rvalid     (mem_rvalid),
        .rdata      (mem_rdata32),
        .init_done  (sdram_init_done),
        .rd_sample  (3'd5),
        .sdram_cke  (O_sdram_cke),
        .sdram_cs_n (O_sdram_cs_n),
        .sdram_ras_n(O_sdram_ras_n),
        .sdram_cas_n(O_sdram_cas_n),
        .sdram_we_n (O_sdram_wen_n),
        .sdram_ba   (O_sdram_ba),
        .sdram_addr (O_sdram_addr),
        .sdram_dqm  (O_sdram_dqm),
        .sdram_dq_out(sdram_dq_out),
        .sdram_dq_oe (sdram_dq_oe),
        .sdram_dq_in (IO_sdram_dq)
    );

    assign IO_sdram_dq = sdram_dq_oe ? sdram_dq_out : 32'bz;

    // Physical SDRAM clock: 0 on the rising edge and 1 on the falling edge of
    // the PLL's phase-shifted output (same trick as project 27).
    ODDR u_sdram_clk (
        .D0 (1'b0),
        .D1 (1'b1),
        .TX (1'b0),
        .CLK(clk_sdram),
        .Q0 (O_sdram_clk),
        .Q1 ()
    );

    // ======================================================================
    // 6. Debug LEDs (active low)
    // ======================================================================
    assign led = ~{
        button_pressed,     // led[5] CPU GPIO button pressed
        cpu_video_enable,   // led[4] display (framebuffer scanout) enabled
        app_ready,          // led[3] image verified, CPU released
        ~loader_fault,      // led[2] on = last transfer rejected
        sdram_init_done,    // led[1] SDRAM initialisation finished
        pll_locked          // led[0] both PLLs locked
    };

    /* verilator lint_off UNUSEDSIGNAL */
    logic unused_ok;
    assign unused_ok = &{1'b0, cpu_result,
                         mark_toggle_unused,
                         uart_rx_overrun, uart_rx_level,
                         mmio_req, mmio_we, mmio_addr, mmio_wdata,
                         mem_rvalid, mem_wnext};
    /* verilator lint_on UNUSEDSIGNAL */

endmodule
