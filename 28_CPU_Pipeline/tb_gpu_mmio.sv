// ---------------------------------------------------------------------------
//  tb_gpu_mmio -- integration test for the GPU block of pipeline_top
//
//  DUTs (same instances/connections as 28_CPU_Pipeline/pipeline_top.sv):
//    cpu_gpu_mmio -> gpu (GPU3D = 0, ext_* command entry)
//    gpu.mem_*  -> SDRAM (behavioural contract model, client b)
//    gpu layer registers -> fb_line -> vdp_video (client a scanout)
//
//  The CPU side of cpu_gpu_mmio is driven the way cpu_mem_adapter drives it:
//  one byte lane per request on a 12-bit offset, word-aligned GPU_CMD gets
//  four lanes. What is checked:
//    1. SYS_STATUS reports SDRAM init / PLL locked / command FIFO ready
//    2. GPU byte registers written through GPU_REG_SEL/GPU_REG_DATA read back
//       (framebuffer base, draw base, layer control, background)
//    3. a CLEAR command word pushed through the CPU window reaches the GPU
//       (GPU_CMD stall until ext_ready) and fills the bitmap framebuffer with
//       the requested colour
//    4. fb_line, configured by those GPU registers, scans out the framebuffer:
//       160-word line reads at fb_base*256 + line*256 and the cleared colour
//       appears on the vdp_video output
//
//  Run it with:  RUN=1 ./build.sh gpu_mmio
// ---------------------------------------------------------------------------
`timescale 1ns/1ps

module tb_gpu_mmio;
    localparam int W = 320;
    localparam int H = 240;
    localparam logic [12:0] FB_WORDS = 13'h0100;   // 256 rows of 256 words (GPU DRAW_BASE reset)
    localparam logic [15:0] CLEAR_COL = 16'hF800;  // RGB565 red

    logic clk     = 1'b0;
    logic clk_pix = 1'b0;
    always #7.94  clk     = ~clk;       // ~63 MHz system clock
    always #19.84 clk_pix = ~clk_pix;   // ~25.2 MHz pixel clock

    logic rst = 1'b1;
    logic rst_pix = 1'b1;

    int tests = 0, fails = 0;

    // ------------------------------------------------------------------
    // CPU-side request bus into cpu_gpu_mmio
    // ------------------------------------------------------------------
    logic        req   = 1'b0;
    logic        we    = 1'b0;
    logic [11:0] addr  = 12'h000;
    logic [7:0]  wdata = 8'h00;
    logic        done;
    logic [31:0] rdata;

    // GPU register bus
    logic [6:0]  g_addr;
    logic [7:0]  g_wdata, g_rdata;
    logic        g_we, g_re;
    logic        ext_valid, ext_ready;
    logic [31:0] ext_word;

    // GPU / fb_line pixel-side
    logic [12:0] g_fb_base;
    logic        base_latched, mark_req, line_start;
    logic [15:0] bg_color, bitmap_key;
    logic [5:0]  g_layer_ctrl;
    logic [7:0]  line_num, underflow;

    // GPU -> SDRAM (client b)
    logic        gm_req, gm_we, gm_ack, gm_wnext, gm_rvalid;
    logic [20:0] gm_addr;
    logic [31:0] gm_wdata, gm_rdata;
    logic [3:0]  gm_wmask;
    logic [8:0]  gm_len;

    // fb_line -> SDRAM (client a)
    logic        fm_req, fm_ack, fm_rvalid;
    logic [20:0] fm_addr;
    logic [8:0]  fm_len;
    logic [31:0] fm_rdata;

    // pixel stream
    logic [10:0] vx;
    logic [9:0]  vy;
    logic [23:0] fb_rgb;
    logic [7:0]  vid_r, vid_g, vid_b;
    logic        vid_de, vid_hs, vid_vs;

    // ------------------------------------------------------------------
    // DUTs
    // ------------------------------------------------------------------
    cpu_gpu_mmio u_mmio (
        .clk            (clk),
        .rst            (rst),
        .req            (req),
        .done           (done),
        .we             (we),
        .addr           (addr),
        .wdata          (wdata),
        .rdata          (rdata),
        .gpu_addr       (g_addr),
        .gpu_wdata      (g_wdata),
        .gpu_we         (g_we),
        .gpu_re         (g_re),
        .gpu_rdata      (g_rdata),
        .cmd_valid      (ext_valid),
        .cmd_word       (ext_word),
        .cmd_ready      (ext_ready),
        .sdram_init_done(1'b1),
        .pll_locked     (1'b1),
        .app_ready      (1'b1),
        .loader_fault   (1'b0),
        .underflow      (underflow),
        .rx_valid       (1'b0),
        .rx_pop         (),
        .rx_data        (8'h00),
        .rx_overrun     (1'b0),
        .rx_level       (16'd0),
        .ard_rx_pop     (),
        .ard_tx_start   (),
        .ard_tx_data    ()
    );

    /* verilator lint_off PINMISSING */
    gpu u_gpu (
        .clk           (clk),
        .rst           (rst),
        .addr          (g_addr),
        .wdata         (g_wdata),
        .we            (g_we),
        .re            (g_re),
        .rdata         (g_rdata),
        .ext_valid     (ext_valid),
        .ext_word      (ext_word),
        .ext_ready     (ext_ready),
        .mem_req       (gm_req),
        .mem_we        (gm_we),
        .mem_addr      (gm_addr),
        .mem_wdata     (gm_wdata),
        .mem_wmask     (gm_wmask),
        .mem_len       (gm_len),
        .mem_ack       (gm_ack),
        .mem_wnext     (gm_wnext),
        .mem_rvalid    (gm_rvalid),
        .mem_rdata     (gm_rdata),
        .fb_base       (g_fb_base),
        .base_latched  (base_latched),
        .bg_color      (bg_color),
        .layer_ctrl    (g_layer_ctrl),
        .bitmap_key    (bitmap_key),
        .mark_req      (mark_req),
        .line_start    (line_start),
        .line_num      (line_num),
        .t3_busy       (1'b0),
        .t3_error      (1'b0)
    );
    /* verilator lint_on PINMISSING */

    fb_line u_fb_line (
        .clk_sys        (clk),
        .rst_sys        (rst),
        .fb_base        (g_fb_base),
        .base_latched   (base_latched),
        .bg_color       (bg_color),
        .layer_ctrl     (g_layer_ctrl[1:0]),
        .bitmap_key     (bitmap_key),
        .mark_req       (mark_req),
        .mark_toggle    (),
        .line_start     (line_start),
        .line_num       (line_num),
        .mem_req        (fm_req),
        .mem_addr       (fm_addr),
        .mem_len        (fm_len),
        .mem_ack        (fm_ack),
        .mem_rvalid     (fm_rvalid),
        .mem_rdata      (fm_rdata),
        .underflow_count(underflow),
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

    // ------------------------------------------------------------------
    // SDRAM model: one shared memory, two independent client FSMs (a = fb_line,
    // b = GPU) with the sdram_ctrl contract (req held to ack, wdata on wnext).
    // ------------------------------------------------------------------
    logic [31:0] mem [0:(1 << 21) - 1];

    typedef enum logic [2:0] {M_IDLE, M_WAIT, M_RD, M_WR, M_ACK} mst_t;
    localparam int LAT = 2;

    // GPU port
    mst_t        gst = M_IDLE;
    logic [20:0] gla;
    logic [8:0]  gln, gk;
    logic        glwe;
    int          glat;

    assign gm_wnext  = (gst == M_WR);
    assign gm_rvalid = (gst == M_RD);
    assign gm_ack    = (gst == M_ACK);
    assign gm_rdata  = mem[gla + 21'(gk)];

    always @(posedge clk) begin
        if (rst) gst <= M_IDLE;
        else case (gst)
            M_IDLE: if (gm_req) begin
                gla <= gm_addr; gln <= gm_len; glwe <= gm_we;
                gk  <= 9'd0;    glat <= LAT;   gst <= M_WAIT;
            end
            M_WAIT: if (glat == 0) gst <= glwe ? M_WR : M_RD;
                    else           glat <= glat - 1;
            M_RD:   if (gk + 9'd1 == gln) gst <= M_ACK; else gk <= gk + 9'd1;
            M_WR: begin
                automatic logic [20:0] wa = gla + 21'(gk);
                for (int b = 0; b < 4; b++)
                    if (gm_wmask[b]) mem[wa][8 * b +: 8] <= gm_wdata[8 * b +: 8];
                if (gk + 9'd1 == gln) gst <= M_ACK; else gk <= gk + 9'd1;
            end
            M_ACK:  gst <= M_IDLE;
            default: gst <= M_IDLE;
        endcase
    end

    // fb_line port
    mst_t        fst = M_IDLE;
    logic [20:0] fla;
    logic [8:0]  fln, fk;
    int          flat;

    assign fm_rvalid = (fst == M_RD);
    assign fm_ack    = (fst == M_ACK);
    assign fm_rdata  = mem[fla + 21'(fk)];

    always @(posedge clk) begin
        if (rst) fst <= M_IDLE;
        else case (fst)
            M_IDLE: if (fm_req) begin
                fla <= fm_addr; fln <= fm_len;
                fk  <= 9'd0;    flat <= LAT;   fst <= M_WAIT;
            end
            M_WAIT: if (flat == 0) fst <= M_RD;
                    else           flat <= flat - 1;
            M_RD:   if (fk + 9'd1 == fln) fst <= M_ACK; else fk <= fk + 9'd1;
            M_ACK:  fst <= M_IDLE;
            default: fst <= M_IDLE;
        endcase
    end

    // scanout observation
    logic saw_line0, saw_line1;
    always @(posedge clk) begin
        if (rst) begin
            saw_line0 <= 1'b0;
            saw_line1 <= 1'b0;
        end else if (fm_req) begin
            if (fm_addr == {FB_WORDS, 8'd0})               saw_line0 <= 1'b1;
            if (fm_addr == {FB_WORDS + 13'd1, 8'd0})       saw_line1 <= 1'b1;
        end
    end

    // ------------------------------------------------------------------
    // CPU MMIO tasks (byte-lane requests, like cpu_mem_adapter)
    // ------------------------------------------------------------------
    task automatic mmio_write(input logic [11:0] off, input logic [7:0] d);
        int guard = 0;
        @(negedge clk);
        req = 1'b1; we = 1'b1; addr = off; wdata = d;
        @(posedge clk);
        #1;
        while (!done) begin
            @(posedge clk); #1;
            if (++guard > 2000) begin
                $display("FATAL: mmio_write 0x%03x timed out", off);
                $fatal(1);
            end
        end
        @(negedge clk);
        req = 1'b0; we = 1'b0;
    endtask

    task automatic mmio_read(input logic [11:0] off, output logic [7:0] d);
        int guard = 0;
        @(negedge clk);
        req = 1'b1; we = 1'b0; addr = off;
        @(posedge clk);
        #1;
        while (!done) begin
            @(posedge clk); #1;
            if (++guard > 2000) begin
                $display("FATAL: mmio_read 0x%03x timed out", off);
                $fatal(1);
            end
        end
        d = rdata[7:0];
        if (off[1:0] == 2'b00) begin
            // 32-bit registers are read at lane 0; the other lanes are unused
        end
        @(negedge clk);
        req = 1'b0;
    endtask

    task automatic mmio_read32(input logic [11:0] off, output logic [31:0] d);
        // one lane is enough: every 32-bit register is returned whole on lane 0
        logic [7:0] b;
        mmio_read(off, b);
        d = {24'b0, b};
    endtask

    task automatic mmio_wr32(input logic [11:0] off, input logic [31:0] d);
        for (int lane = 0; lane < 4; lane++)
            mmio_write(off + 12'(lane), d[8 * lane +: 8]);
    endtask

    task automatic gpu_reg_wr(input logic [6:0] r, input logic [7:0] v);
        mmio_write(12'h00C, {1'b0, r});     // GPU_REG_SEL
        mmio_write(12'h010, v);             // GPU_REG_DATA
    endtask

    task automatic gpu_reg_rd(input logic [6:0] r, output logic [7:0] v);
        mmio_write(12'h00C, {1'b0, r});     // GPU_REG_SEL
        mmio_read (12'h010, v);             // GPU_REG_DATA
    endtask

    task automatic expect32(input string name, input logic [31:0] got, input logic [31:0] want);
        tests++;
        if (got !== want) begin
            fails++;
            $display("FAIL  %s: got 0x%08x, expected 0x%08x", name, got, want);
        end else begin
            $display("pass  %s", name);
        end
    endtask

    function automatic logic [15:0] pixel(input int x, input int y);
        logic [31:0] wv = mem[(int'(FB_WORDS) + y) * 256 + (x >> 1)];
        return x[0] ? wv[31:16] : wv[15:0];
    endfunction

    // ------------------------------------------------------------------
    // Test
    // ------------------------------------------------------------------
    initial begin
        logic [31:0] v;
        logic [7:0]  b;
        int          bad;

        for (int i = 0; i < (1 << 21); i++) mem[i] = 32'h0;

        repeat (10) @(posedge clk);
        rst = 1'b0;
        repeat (4) @(posedge clk);
        rst_pix = 1'b0;
        repeat (4) @(posedge clk);

        // ---- 1. SYS_STATUS through the CPU window ----
        mmio_read32(12'h008, v);
        expect32("SYS_STATUS: SDRAM init, PLL locked, command FIFO ready",
                 v & 32'h7, 32'h7);

        // ---- 2. GPU byte registers ----
        gpu_reg_rd(7'h46, b);   // DRAW_LO  (reset 256)
        expect32("GPU_REG_DRAW_LO reset value is 0x00", {24'b0, b}, 32'h00);
        gpu_reg_rd(7'h47, b);   // DRAW_HI
        expect32("GPU_REG_DRAW_HI reset value is 0x01", {24'b0, b}, 32'h01);

        gpu_reg_wr(7'h44, FB_WORDS[7:0]);            // FB_BASE_LO = 0x00
        gpu_reg_wr(7'h45, {3'b0, FB_WORDS[12:8]});   // FB_BASE_HI = 0x01
        gpu_reg_wr(7'h48, 8'h00);                    // BG_COLOR_LO
        gpu_reg_wr(7'h49, 8'h00);                    // BG_COLOR_HI
        gpu_reg_wr(7'h4C, 8'h00);                    // BITMAP_KEY_LO
        gpu_reg_wr(7'h4D, 8'h00);                    // BITMAP_KEY_HI
        gpu_reg_wr(7'h4A, 8'h01);                    // LAYER_CTRL: bitmap on

        gpu_reg_rd(7'h44, b);
        expect32("GPU_REG_FB_BASE_LO reads back 0x00", {24'b0, b}, 32'h00);
        gpu_reg_rd(7'h45, b);
        expect32("GPU_REG_FB_BASE_HI reads back 0x01", {24'b0, b}, 32'h01);
        gpu_reg_rd(7'h4A, b);
        expect32("GPU_REG_LAYER_CTRL reads back 0x01", {24'b0, b}, 32'h01);

        // ---- 3. CLEAR command through GPU_CMD (four byte lanes) ----
        mmio_wr32(12'h000, {8'h01, 8'h00, CLEAR_COL});   // op CLEAR, colour
        // poll GPU_STATUS until the GPU has finished the clear. Wait a few
        // cycles first: busy rises a cycle or two after the command word is
        // accepted, so an immediate read could see the pre-command idle state.
        repeat (8) @(posedge clk);
        begin : wait_clear
            int guard = 0;
            do begin
                mmio_read32(12'h004, v);
                if (++guard > 200_000) begin
                    $display("FATAL: GPU still busy after 200000 status polls");
                    $fatal(1);
                end
            end while (v[0]);
        end
        expect32("GPU_STATUS after CLEAR: no error, no overflow",
                 {30'b0, v[2:1]}, 32'h0);

        bad = 0;
        for (int y = 0; y < H; y++)
            for (int x = 0; x < W; x++)
                if (pixel(x, y) !== CLEAR_COL) bad++;
        tests++;
        if (bad != 0) begin
            fails++;
            $display("FAIL  CLEAR filled the framebuffer: %0d wrong pixel(s)", bad);
        end else begin
            $display("pass  CLEAR filled all %0d x %0d pixels at draw base 0x%03x",
                     W, H, FB_WORDS);
        end

        // ---- 4. fb_line scanout driven by the GPU's layer registers ----
        begin : wait_scan
            int guard = 0;
            while (!(saw_line0 && saw_line1)) begin
                @(posedge clk);
                if (++guard > 20_000_000) begin
                    $display("FATAL: fb_line never read lines 0/1 of the framebuffer");
                    $fatal(1);
                end
            end
        end
        tests++;
        $display("pass  fb_line issued line reads at fb_base*256 (0x%06x) and (fb_base+1)*256",
                 {FB_WORDS, 8'd0});

        // wait for the cleared colour on the video output (x = 200, y = 120)
        begin : wait_pixel
            int guard = 0;
            while (!(vid_de && vx == 11'd200 && vy == 10'd120)) begin
                @(negedge clk_pix);
                if (++guard > 4_000_000) begin
                    $display("FATAL: no video pixel at (200,120)");
                    $fatal(1);
                end
            end
        end
        tests++;
        if (vid_r >= 8'hF8 && vid_g === 8'h00 && vid_b === 8'h00) begin
            $display("pass  vdp_video shows the GPU-cleared colour 0xF800 at (200,120)");
        end else begin
            fails++;
            $display("FAIL  vdp_video pixel at (200,120) is %02x%02x%02x, expected red",
                     vid_r, vid_g, vid_b);
        end

        $display("");
        $display("%0d checks, %0d failed", tests, fails);
        if (fails == 0) $display("ALL TESTS PASSED");
        else            $display("TESTS FAILED");
        $finish;
    end
endmodule
