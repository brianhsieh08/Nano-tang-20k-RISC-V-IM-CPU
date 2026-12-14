// ============================================================================
//  tb_display.sv -- display chain test for 28_CPU_Pipeline (pipeline_top.sv)
// ----------------------------------------------------------------------------
//  Checks the restored HDMI path (fb_line -> vdp_video), excluding the pin
//  serializer (dvi_tx, which needs Gowin OSER10):
//    * fb_line issues 160-word line reads on client "a" with
//      mem_addr = fb_base * 256 + line * 256 for fb_base = 13'd2
//      (i.e. CPU video_fb_base = 0x1000 + 2*1024 = 0x1800, bitmap in memory).
//    * With layer_ctrl = 01 the bitmap is shown: a framebuffer full of
//      0xF800 (RGB565 red) produces red pixels on the video output.
//    * With layer_ctrl = 00 the bitmap is hidden: output is bg_color (black).
//  Run with:  RUN=1 ./build.sh display
// ============================================================================
module tb_display;

    localparam int WORDS = 160;              // 320 px / 2 px per word

    logic clk = 1'b0;
    always #5 clk = ~clk;                    // one clock for both domains here

    logic        rst;
    logic        fb_req;
    logic [20:0] fb_addr;
    logic [8:0]  fb_len;
    logic        fb_ack;
    logic        fb_rvalid;
    logic [31:0] mem_rdata;

    logic [12:0] fb_base;
    logic [1:0]  layer_ctrl;

    logic [10:0] vx;
    logic [9:0]  vy;
    logic [23:0] fb_rgb;
    logic [7:0]  vid_r, vid_g, vid_b;
    logic        vid_de, vid_hs, vid_vs;

    // ---- memory responder (models SDRAM client "a", 160-beat reads) --------
    logic        busy;
    logic [20:0] cur_addr;
    int          beat;
    logic        last_addr_ok;
    logic [20:0] first_addr;
    logic        first_addr_seen;
    logic        saw_line0, saw_line1;

    assign fb_ack = busy && (beat == WORDS - 1);

    always_ff @(posedge clk) begin
        fb_rvalid <= 1'b0;
        if (rst) begin
            busy            <= 1'b0;
            beat            <= 0;
            first_addr_seen <= 1'b0;
            first_addr      <= '0;
            last_addr_ok    <= 1'b0;
            saw_line0       <= 1'b0;
            saw_line1       <= 1'b0;
        end else if (!busy) begin
            if (fb_req) begin
                busy     <= 1'b1;
                if (fb_addr == {fb_base, 8'd0})        saw_line0 <= 1'b1;
                if (fb_addr == {fb_base + 13'd1, 8'd0}) saw_line1 <= 1'b1;
                beat     <= 0;
                cur_addr <= fb_addr;
                if (!first_addr_seen) begin
                    first_addr      <= fb_addr;
                    first_addr_seen <= 1'b1;
                end
            end
        end else if (fb_req) begin
            // one beat per cycle while req is held
            fb_rvalid <= 1'b1;
            beat      <= beat + 1;
            if (fb_ack) begin
                busy <= 1'b0;
                beat <= 0;
            end
        end
    end

    // framebuffer: every pixel 0xF800 (red); returns 0xF800F800 per word
    assign mem_rdata = {16'hF800, 16'hF800};

    fb_line u_fb_line (
        .clk_sys        (clk),
        .rst_sys        (rst),
        .fb_base        (fb_base),
        .base_latched   (),
        .bg_color       (16'h0000),
        .layer_ctrl     (layer_ctrl),
        .bitmap_key     (16'h0000),
        .mark_req       (1'b0),
        .mark_toggle    (),
        .line_start     (),
        .line_num       (),
        .mem_req        (fb_req),
        .mem_addr       (fb_addr),
        .mem_len        (fb_len),
        .mem_ack        (fb_ack),
        .mem_rvalid     (fb_rvalid),
        .mem_rdata      (mem_rdata),
        .underflow_count(),
        .clk_pix        (clk),
        .rst_pix        (rst),
        .x              (vx),
        .y              (vy),
        .rgb            (fb_rgb)
    );

    vdp_video u_video (
        .clk_pix (clk),
        .rst     (rst),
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
        .vsync   (vid_vs),
        .vblank  (),
        .frame_start()
    );

    // ---- checks -------------------------------------------------------------
    int unsigned frames;
    int unsigned red_pixels;
    int unsigned black_pixels;
    int unsigned bad_pixels;
    logic [1:0]  phase;

    // Sample the pixel one cycle after vx/vy (rgb valid one clock after x,y).
    always_ff @(posedge clk) begin
        if (!rst && vid_de) begin
            if (phase == 2'd1) begin            // bitmap enabled: expect red
                if (vid_r == 8'hFF && vid_g == 8'h00 && vid_b == 8'h00)
                    red_pixels <= red_pixels + 1;
                else if (vx >= 11'd8 && vy >= 10'd8)
                    bad_pixels <= bad_pixels + 1;
            end else if (phase == 2'd2) begin   // bitmap disabled: expect black
                if (vid_r == 8'h00 && vid_g == 8'h00 && vid_b == 8'h00)
                    black_pixels <= black_pixels + 1;
                else begin
                    bad_pixels <= bad_pixels + 1;
                    if (bad_pixels < 6)
                        $display("[bad] t=%0t x=%0d y=%0d rgb=%02x%02x%02x", $time, vx, vy, vid_r, vid_g, vid_b);
                end
            end
        end
    end

    // Count completed frames via vsync rising edge.
    logic vs_q;
    always_ff @(posedge clk) begin
        vs_q <= vid_vs;
        if (!rst && vid_vs && !vs_q) frames <= frames + 1;
    end

    initial begin
        rst         = 1'b1;
        phase       = 2'd1;
        fb_base     = 13'd2;        // CPU video_fb_base = 0x1000 + 2*1024
        layer_ctrl  = 2'b01;
        frames      = 0;
        red_pixels  = 0;
        black_pixels = 0;
        bad_pixels  = 0;
        repeat (5) @(posedge clk);
        rst = 1'b0;

        // --- Phase 1: bitmap enabled, wait for 2 frames to fill line buffers
        wait (frames >= 2);
        @(posedge clk);
        phase = 2'd3;               // pause sampling while switching

        // client "a" must have read line 0 at fb_base*256 and line 1 at
        // (fb_base+1)*256 (first request is line 1 with frame_base still 0,
        // same as the GPU top; line 0 then latches frame_base)
        if (!saw_line0 || !saw_line1) begin
            $display("FAIL: line addresses missing (line0=%b line1=%b, first=0x%08x)",
                     saw_line0, saw_line1, first_addr);
            $finish;
        end
        if (red_pixels < 1000) begin
            $display("FAIL: bitmap enabled but only %0d red pixels seen", red_pixels);
            $finish;
        end

        // --- Phase 2: bitmap disabled -> background (black)
        layer_ctrl = 2'b00;
        phase      = 2'd2;
        frames     = 0;
        bad_pixels = 0;             // phase 1 includes the startup frame
        wait (frames >= 2);
        @(posedge clk);

        if (black_pixels < 1000 || bad_pixels != 0) begin
            $display("FAIL: bitmap disabled: %0d black pixels, %0d bad",
                     black_pixels, bad_pixels);
            $finish;
        end

        $display("PASS: display chain — %0d red pixels (bitmap on), %0d black pixels (bitmap off), first line addr 0x%08x",
                 red_pixels, black_pixels, first_addr);
        $finish;
    end

    initial begin
        #50_000_000;
        $display("FAIL: timeout (frames=%0d)", frames);
        $finish;
    end

endmodule
