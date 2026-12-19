// ============================================================================
//  pipeline_top.sv -- Tang Nano 20K board top for the 5-stage pipelined CPU
//                     (28_CPU_Pipeline/cpu_pipeline.sv), SDRAM-loaded
// ----------------------------------------------------------------------------
//  Same boot flow and GPU/display block as 27_CPU_GPU/cpu_gpu_top.sv, with the
//  5-stage pipelined CPU in place of the single-cycle CPU:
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
//    * CPU registers 0x0080_0000..0x0080_0FFF (same window as project 27) go
//      through cpu_mem_adapter's mmio port to cpu_gpu_mmio: GPU command word
//      (GPU_CMD), GPU byte registers via GPU_REG_SEL/GPU_REG_DATA, status and
//      the UART RX data/status registers. The CPU's own 0x1000_00xx MMIO (UART
//      TX, GPIO button, legacy display) is handled inside cpu_pipeline.
//    * The GPU (reduced 2D configuration, GPU3D = 0) is wired exactly as in 27:
//      commands come from cpu_gpu_mmio (ext_*), drawing memory traffic goes
//      out on SDRAM arbiter client b, and its layer registers configure the
//      fb_line scanout on client a.
//    * There is one SDRAM controller (sdram_ctrl, 63 MHz, 4-client
//      round-robin arbiter). Client a = display scanout (fb_line reading the
//      GPU-configured bitmap framebuffer), client b = GPU draw traffic,
//      client c = CPU (cache line fills + data), client d = program loader.
//
//  USAGE (same as project 27):
//    1. Build:   bash 28_CPU_Pipeline/CPU_pipeline_build.sh
//    2. Flash:   openFPGALoader -b tangnano20k 28_CPU_Pipeline/build/pipeline.fs
//    3. Load app: python3 27_CPU_GPU/tools/send_program.py app.hex -p /dev/cu.usbserial-XXXX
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

    // PLL lock status (exposed from cpu_gpu_clocks)
    logic        pll_ser_lock;   // serialiser PLL locked -> pixel clock source
    logic        pll_sys_lock;   // system PLL locked -> CPU/SDRAM clock source

    cpu_gpu_clocks u_clocks (
        .clk_27m   (clk),
        .rst_req   (btn_s1),
        .clk_sys   (clk_sys),
        .clk_pix   (clk_pix),
        .clk_ser   (clk_ser),
        .clk_sdram (clk_sdram),
        .rst_sys   (rst_sys),
        .rst_pix   (rst_pix),
        .pll_locked(pll_locked),
        .pll_ser_lock(pll_ser_lock),
        .pll_sys_lock(pll_sys_lock)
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
        .CLK_HZ (45_000_000),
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
        .DEBOUNCE_CYCLES(450_000)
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
        .CLK_HZ(45_000_000),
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

    // uart_rx_fifo has two consumers: the loader while it is receiving an
    // image, and the CPU's UART_RX_DATA register (via cpu_gpu_mmio) afterwards.
    // The loader only pops in its receive states and the CPU is in reset until
    // the loader is finished, so the two can never pop the same byte.
    logic mmio_rx_pop;
    assign uart_rx_pop = loader_rx_pop | mmio_rx_pop;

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

    // Register window: CPU addresses 0x0080_0000..0x0080_0FFF are decoded by
    // cpu_mem_adapter (same window as project 27) and land on cpu_gpu_mmio,
    // which drives the GPU registers/command FIFO and the status/legacy UART
    // registers. The CPU's own MMIO (0x1000_00xx: UART data, GPIO, legacy
    // display) is still handled inside cpu_pipeline.
    logic        mmio_req, mmio_we;
    logic [11:0] mmio_addr;
    logic [7:0]  mmio_wdata;
    logic        mmio_done;
    logic [31:0] mmio_rdata;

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
        .mmio_done  (mmio_done),
        .mmio_rdata (mmio_rdata)
    );

    // ======================================================================
    // 4b. GPU register block + GPU (reduced 2D configuration, GPU3D = 0)
    //     cpu_gpu_mmio, gpu and tri_span are used verbatim from project 27.
    // ======================================================================
    logic [6:0]  gpu_addr;
    logic [7:0]  gpu_wdata;
    logic        gpu_we;
    logic        gpu_re;
    logic [7:0]  gpu_rdata;

    logic        cmd_valid;
    logic [31:0] cmd_word;
    logic        cmd_ready;

    logic        g_req, g_we, g_ack, g_wnext, g_rvalid;
    logic [20:0] g_addr;
    logic [31:0] g_wdata;
    logic [3:0]  g_wmask;
    logic [8:0]  g_len;

    logic [12:0] gpu_fb_base;
    logic        base_latched;
    logic [15:0] bg_color;
    logic [5:0]  layer_ctrl;
    logic [15:0] bitmap_key;
    logic        mark_req;
    logic        line_start;
    logic [7:0]  line_num;
    logic [7:0]  underflow_count;

    cpu_gpu_mmio u_mmio (
        .clk            (clk_sys),
        .rst            (rst_sys),
        .req            (mmio_req),
        .done           (mmio_done),
        .we             (mmio_we),
        .addr           (mmio_addr),
        .wdata          (mmio_wdata),
        .rdata          (mmio_rdata),
        .gpu_addr       (gpu_addr),
        .gpu_wdata      (gpu_wdata),
        .gpu_we         (gpu_we),
        .gpu_re         (gpu_re),
        .gpu_rdata      (gpu_rdata),
        .cmd_valid      (cmd_valid),
        .cmd_word       (cmd_word),
        .cmd_ready      (cmd_ready),
        .sdram_init_done(sdram_init_done),
        .pll_locked     (pll_locked),
        .app_ready      (app_ready),
        .loader_fault   (loader_fault),
        .underflow      (underflow_count),
        .rx_valid       (uart_rx_valid),
        .rx_pop         (mmio_rx_pop),
        .rx_data        (uart_rx_data),
        .rx_overrun     (uart_rx_overrun),
        .rx_level       (uart_rx_level),
        // Second serial port (ARD) is not wired in this top: the pins are
        // not in constraints/pipeline_top.cst. Inputs use the module defaults.
        .ard_rx_pop     (),
        .ard_tx_start   (),
        .ard_tx_data    ()
    );

    // Same "ports left open" note as 27_CPU_GPU/cpu_gpu_top.sv: the open
    // outputs belong to the parts of the GPU that are not in this
    // configuration (tile / sprite / palette / audio / 3D outputs consumed by
    // the excluded line_compositor / audio_out / raster3d), plus GPU_STATUS
    // READY; layer_ctrl[5:2] carries the non-bitmap layer enables.
    /* verilator lint_off PINMISSING */
    gpu u_gpu (
        .clk       (clk_sys),
        .rst       (rst_sys),
        .addr      (gpu_addr),
        .wdata     (gpu_wdata),
        .we        (gpu_we),
        .re        (gpu_re),
        .rdata     (gpu_rdata),
        .ext_valid (cmd_valid),
        .ext_word  (cmd_word),
        .ext_ready (cmd_ready),
        .mem_req   (g_req),
        .mem_we    (g_we),
        .mem_addr  (g_addr),
        .mem_wdata (g_wdata),
        .mem_wmask (g_wmask),
        .mem_len   (g_len),
        .mem_ack   (g_ack),
        .mem_wnext (g_wnext),
        .mem_rvalid(g_rvalid),
        .mem_rdata (mem_rdata32),
        .fb_base   (gpu_fb_base),
        .base_latched(base_latched),
        .bg_color  (bg_color),
        .layer_ctrl(layer_ctrl),
        .bitmap_key(bitmap_key),
        .mark_req  (mark_req),
        .line_start(line_start),
        .line_num  (line_num),
        .t3_busy   (1'b0),
        .t3_error  (1'b0)
    );
    /* verilator lint_on PINMISSING */

    // ======================================================================
    // 4c. Display: fb_line (bitmap layer) -> vdp_video timing -> dvi_tx
    //     Same chain as 27_CPU_GPU/cpu_gpu_top.sv, configured by the GPU's
    //     layer registers (base / bg color / layer_ctrl / key / mark).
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

    fb_line u_fb_line (
        .clk_sys        (clk_sys),
        .rst_sys        (rst_sys),
        .fb_base        (gpu_fb_base),
        .base_latched   (base_latched),
        .bg_color       (bg_color),
        .layer_ctrl     (layer_ctrl[1:0]),
        .bitmap_key     (bitmap_key),
        .mark_req       (mark_req),
        .mark_toggle    (mark_toggle_unused),
        .line_start     (line_start),
        .line_num       (line_num),
        .mem_req        (fb_req),
        .mem_addr       (fb_addr),
        .mem_len        (fb_len),
        .mem_ack        (fb_ack),
        .mem_rvalid     (fb_rvalid),
        .mem_rdata      (mem_rdata32),
        .underflow_count(underflow_count),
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

    // Pixel clock heartbeat (diagnostic)
    logic [23:0] pix_heartbeat;
    always_ff @(posedge clk_pix) pix_heartbeat <= pix_heartbeat + 1'b1;

    // Test pattern bypass: when test_pattern_en is high, output solid red
    // to verify dvi_tx/TMDS independently of fb_line/vdp_video.
    logic test_pattern_en;
    assign test_pattern_en = 1'b0;  // set to 1'b1 to force red screen

    logic [7:0] disp_r, disp_g, disp_b;
    logic       disp_de, disp_hs, disp_vs;

    always_comb begin
        if (test_pattern_en) begin
            disp_r = 8'hFF; disp_g = 8'h00; disp_b = 8'h00;  // solid red
            disp_de = 1'b1;
            disp_hs = vid_hs;
            disp_vs = vid_vs;
        end else begin
            // vdp_video outputs are already 8-bit RGB888
            disp_r = vid_r;
            disp_g = vid_g;
            disp_b = vid_b;
            disp_de = vid_de;
            disp_hs = vid_hs;
            disp_vs = vid_vs;
        end
    end

    dvi_tx u_dvi (
        .clk_pix   (clk_pix),
        .clk_ser   (clk_ser),
        .rst       (rst_pix),
        .r         (disp_r),
        .g         (disp_g),
        .b         (disp_b),
        .de        (disp_de),
        .hsync     (disp_hs),
        .vsync     (disp_vs),
        .tmds_clk_p(tmds_clk_p),
        .tmds_clk_n(tmds_clk_n),
        .tmds_d_p  (tmds_d_p),
        .tmds_d_n  (tmds_d_n)
    );

    // ======================================================================
    // 5. SDRAM: display (a) + GPU (b) + CPU (c) + loader (d) -> 63 MHz controller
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
        .b_req   (g_req),
        .b_we    (g_we),
        .b_addr  (g_addr),
        .b_wdata (g_wdata),
        .b_wmask (g_wmask),
        .b_len   (g_len),
        .b_ack   (g_ack),
        .b_rvalid(g_rvalid),
        .b_wnext (g_wnext),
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
        .CLK_HZ(45_000_000)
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

    // Debug LEDs (active low)
    // led[0] = pll_ser_lock (pixel clock PLL)  -- critical for HDMI
    // led[1] = pll_sys_lock   (CPU/SDRAM PLL)   -- critical for CPU
    // led[2] = pix_heartbeat[23]  (blinks if clk_pix is running) -- DIAGNOSTIC
    // led[3] = app_ready
    // led[4] = |layer_ctrl[1:0] GPU layer enable
    // led[5] = button_pressed
    assign led = ~{
        button_pressed,     // led[5] CPU GPIO button pressed
        |layer_ctrl[1:0],   // led[4] GPU layer_ctrl enables the bitmap layer
        app_ready,          // led[3] image verified, CPU released
        pix_heartbeat[23],  // led[2] clk_pix heartbeat (blinks = pixel clock running)
        pll_sys_lock,       // led[1] system PLL locked (CPU/SDRAM)
        pll_ser_lock        // led[0] serialiser PLL locked (pixel clock)
    };

    /* verilator lint_off UNUSEDSIGNAL */
    logic unused_ok;
    assign unused_ok = &{1'b0, cpu_result,
                         cpu_video_fb_base, cpu_video_enable,
                         layer_ctrl[5:2],
                         mark_toggle_unused,
                         mem_rvalid, mem_wnext};
    /* verilator lint_on UNUSEDSIGNAL */

endmodule
