// ---------------------------------------------------------------------------
//  tb_gpu_tri -- tests for the flat-colour filled triangle command (TRI, 0x20)
//
//  DUT: the real command engine third_party/tang-tiny-gpu/rtl/vdp/gpu.sv
//       (GPU3D = 0) with tri_span.sv, driven through its word command entry
//       (ext_valid / ext_word / ext_ready) exactly as cpu_gpu_mmio.sv does.
//
//  SDRAM is replaced by a small model of the sdram_ctrl contract (req held to
//  ack, one wdata/wmask consumed per wnext cycle, ack after the last word).
//  The model also counts how many times every framebuffer pixel is written and
//  flags any write outside the 320x240 drawing framebuffer, which is what lets
//  the tests prove "no cracks, no double-drawn edge, nothing off screen".
//
//  Expected pictures come from two independent sources:
//    * hand-computed facts (pixel counts of a small right triangle, rectangles
//      that must be covered exactly once by the triangles they are split into)
//    * a brute-force per-pixel reference (ref_inside) that evaluates the
//      documented rule directly: pixel centre (x+0.5, y+0.5), top-left rule.
//
//  Run it with sim/run_tri_sim.sh.
// ---------------------------------------------------------------------------
`timescale 1ns/1ps

module tb;
    localparam int W = 320;
    localparam int H = 240;
    localparam int DRAW_ROW0 = 256;     // gpu.sv reset value of DRAW_BASE, in 256-word rows
    localparam int LAT = 2;             // model latency from req to the first word

    logic clk = 1'b0;
    logic rst = 1'b1;
    always #7.94 clk = ~clk;            // ~63 MHz

    longint cycles = 0;
    always @(posedge clk) cycles <= cycles + 1;

    // ------------------------------------------------------------------
    // GPU (real RTL)
    // ------------------------------------------------------------------
    logic [6:0]  addr  = 7'h40;         // parked on GPU_STATUS, never strobed
    logic [7:0]  wdata = 8'h00;
    logic        we    = 1'b0;
    logic        re    = 1'b0;
    logic [7:0]  rdata;                 // {overflow, error, busy}

    logic        ext_valid = 1'b0;
    logic [31:0] ext_word  = 32'h0;
    logic        ext_ready;

    logic        mem_req, mem_we, mem_ack, mem_wnext, mem_rvalid;
    logic [20:0] mem_addr;
    logic [31:0] mem_wdata, mem_rdata;
    logic [3:0]  mem_wmask;
    logic [8:0]  mem_len;

    gpu u_gpu (
        .clk, .rst, .addr, .wdata, .we, .re, .rdata,
        .ext_valid, .ext_word, .ext_ready,
        .mem_req, .mem_we, .mem_addr, .mem_wdata, .mem_wmask, .mem_len,
        .mem_ack, .mem_wnext, .mem_rvalid, .mem_rdata,
        .base_latched(1'b1), .line_start(1'b0), .line_num(8'd0),
        .t3_busy(1'b0), .t3_error(1'b0)
    );

    // ------------------------------------------------------------------
    // SDRAM contract model + write accounting
    // ------------------------------------------------------------------
    logic [31:0] mem [0:(1 << 21) - 1];
    int          wr_cnt [0:H-1][0:W-1];     // writes per pixel since reset_counts()
    int          oob_writes  = 0;           // word writes outside the draw framebuffer
    int          half_writes = 0;           // a pixel written with only one of its two bytes

    typedef enum logic [2:0] {M_IDLE, M_WAIT, M_RD, M_WR, M_ACK} mst_t;
    mst_t        st = M_IDLE;
    logic [20:0] la;
    logic [8:0]  ln, k;
    logic        lwe;
    int          lat_t;

    assign mem_wnext  = (st == M_WR);
    assign mem_rvalid = (st == M_RD);
    assign mem_ack    = (st == M_ACK);
    assign mem_rdata  = mem[la + 21'(k)];

    always @(posedge clk) begin
        if (rst) begin
            st <= M_IDLE;
        end else begin
            case (st)
                M_IDLE: if (mem_req) begin
                    la <= mem_addr; ln <= mem_len; lwe <= mem_we;
                    k  <= 9'd0;     lat_t <= LAT;  st <= M_WAIT;
                end
                M_WAIT: if (lat_t == 0) st <= lwe ? M_WR : M_RD;
                        else            lat_t <= lat_t - 1;
                M_RD:   if (k + 9'd1 == ln) st <= M_ACK; else k <= k + 9'd1;
                M_WR: begin
                    // the word on the bus NOW is the one consumed (client advances on wnext)
                    automatic int wa  = int'(la) + int'(k);
                    automatic int row = (wa >> 8) - DRAW_ROW0;
                    automatic int col = wa & 255;
                    for (int b = 0; b < 4; b++)
                        if (mem_wmask[b]) mem[wa][8 * b +: 8] <= mem_wdata[8 * b +: 8];
                    if (row < 0 || row >= H || col >= W / 2) begin
                        if (mem_wmask != 4'h0) oob_writes++;
                    end else begin
                        if (mem_wmask[1:0] != 2'b00) wr_cnt[row][2 * col]++;
                        if (mem_wmask[3:2] != 2'b00) wr_cnt[row][2 * col + 1]++;
                        if (mem_wmask[1:0] == 2'b01 || mem_wmask[1:0] == 2'b10 ||
                            mem_wmask[3:2] == 2'b01 || mem_wmask[3:2] == 2'b10) half_writes++;
                    end
                    if (k + 9'd1 == ln) st <= M_ACK; else k <= k + 9'd1;
                end
                M_ACK:  st <= M_IDLE;
                default: st <= M_IDLE;
            endcase
        end
    end

    function automatic logic [15:0] pixel(input int x, input int y);
        logic [31:0] wv = mem[(DRAW_ROW0 + y) * 256 + (x >> 1)];
        return x[0] ? wv[31:16] : wv[15:0];
    endfunction

    // ------------------------------------------------------------------
    // Expected picture (painter's model of the commands issued so far)
    // ------------------------------------------------------------------
    logic [15:0] exp_px  [0:H-1][0:W-1];
    int          exp_cnt [0:H-1][0:W-1];
    logic [15:0] snap    [0:H-1][0:W-1];
    int cx0 = 0, cx1 = W - 1, cy0 = 0, cy1 = H - 1;     // clip rectangle, inclusive

    int tests = 0, fails = 0;

    // The documented rule, evaluated per pixel with 64-bit arithmetic:
    // sample at the pixel centre; a centre exactly on an edge belongs to the
    // triangle only if that edge is a top edge or a left edge.
    function automatic bit ref_inside(input int px, input int py,
                                      input int x0, input int y0, input int x1, input int y1,
                                      input int x2, input int y2);
        longint ax [3];
        longint ay [3];
        longint area, dx, dy, e, t;
        bit tl;
        ax[0] = x0; ay[0] = y0; ax[1] = x1; ay[1] = y1; ax[2] = x2; ay[2] = y2;
        area = (ax[1] - ax[0]) * (ay[2] - ay[0]) - (ay[1] - ay[0]) * (ax[2] - ax[0]);
        if (area == 0) return 1'b0;
        if (area < 0) begin
            t = ax[1]; ax[1] = ax[2]; ax[2] = t;
            t = ay[1]; ay[1] = ay[2]; ay[2] = t;
        end
        for (int i = 0; i < 3; i++) begin
            automatic int j = (i + 1) % 3;
            dx = ax[j] - ax[i];
            dy = ay[j] - ay[i];
            e  = dx * (2 * longint'(py) + 1 - 2 * ay[i]) - dy * (2 * longint'(px) + 1 - 2 * ax[i]);
            tl = (dy < 0) || (dy == 0 && dx > 0);
            if (e < 0 || (e == 0 && !tl)) return 1'b0;
        end
        return 1'b1;
    endfunction

    task automatic reset_counts();
        for (int y = 0; y < H; y++)
            for (int x = 0; x < W; x++) begin
                wr_cnt[y][x]  = 0;
                exp_cnt[y][x] = 0;
            end
        oob_writes  = 0;
        half_writes = 0;
    endtask

    // ------------------------------------------------------------------
    // Command submission (same handshake as cpu_gpu_mmio.sv: hold valid until ready)
    // ------------------------------------------------------------------
    task automatic push(input logic [31:0] w);
        @(negedge clk);
        ext_word  = w;
        ext_valid = 1'b1;
        while (!ext_ready) @(negedge clk);
        @(posedge clk);
        #1 ext_valid = 1'b0;
    endtask

    task automatic wait_idle();
        longint t0 = cycles;
        @(negedge clk);
        while (rdata[0]) begin
            @(negedge clk);
            if (cycles - t0 > 64'd20_000_000) begin
                $display("FATAL: GPU still busy after 20M cycles");
                $fatal(1);
            end
        end
    endtask

    task automatic cmd_clear(input logic [15:0] c);
        push({8'h01, 8'h00, c});
        for (int y = 0; y < H; y++)
            for (int x = 0; x < W; x++) begin
                exp_px[y][x] = c;
                exp_cnt[y][x]++;
            end
    endtask

    task automatic cmd_rect(input int x, input int y, input int w, input int h, input logic [15:0] c);
        push({8'h02, 8'h00, c});
        push({16'(y), 16'(x)});
        push({16'(h), 16'(w)});
        for (int yy = y; yy < y + h; yy++)
            for (int xx = x; xx < x + w; xx++)
                if (xx >= cx0 && xx <= cx1 && yy >= cy0 && yy <= cy1) begin
                    exp_px[yy][xx] = c;
                    exp_cnt[yy][xx]++;
                end
    endtask

    task automatic cmd_clip(input int x0, input int y0, input int x1, input int y1);
        push({8'h07, 24'h0});
        push({16'(y0), 16'(x0)});
        push({16'(y1), 16'(x1)});
        cx0 = x0; cy0 = y0; cx1 = x1; cy1 = y1;
    endtask

    // The command under test:  {0x20, 0x00, colour}  {y0,x0}  {y1,x1}  {y2,x2}   (signed 16-bit)
    task automatic cmd_tri(input int x0, input int y0, input int x1, input int y1,
                           input int x2, input int y2, input logic [15:0] c);
        push({8'h20, 8'h00, c});
        push({16'(y0), 16'(x0)});
        push({16'(y1), 16'(x1)});
        push({16'(y2), 16'(x2)});
        for (int y = cy0; y <= cy1; y++)
            for (int x = cx0; x <= cx1; x++)
                if (ref_inside(x, y, x0, y0, x1, y1, x2, y2)) begin
                    exp_px[y][x] = c;
                    exp_cnt[y][x]++;
                end
    endtask

    // Compare the framebuffer and the per-pixel write counts with the model.
    task automatic check(input string name);
        int bad_px = 0, bad_cnt = 0, problems = 0;
        wait_idle();
        for (int y = 0; y < H; y++)
            for (int x = 0; x < W; x++) begin
                if (pixel(x, y) !== exp_px[y][x]) begin
                    if (bad_px < 4)
                        $display("    pixel (%0d,%0d): got %04h, expected %04h", x, y, pixel(x, y), exp_px[y][x]);
                    bad_px++;
                end
                if (wr_cnt[y][x] != exp_cnt[y][x]) begin
                    if (bad_cnt < 4)
                        $display("    pixel (%0d,%0d): written %0d time(s), expected %0d", x, y, wr_cnt[y][x], exp_cnt[y][x]);
                    bad_cnt++;
                end
            end
        if (bad_px != 0)      begin problems++; $display("    %0d wrong pixel(s)", bad_px); end
        if (bad_cnt != 0)     begin problems++; $display("    %0d pixel(s) with a wrong write count", bad_cnt); end
        if (oob_writes != 0)  begin problems++; $display("    %0d write(s) outside the framebuffer", oob_writes); end
        if (half_writes != 0) begin problems++; $display("    %0d half-pixel write(s)", half_writes); end
        if (rdata[1])         begin problems++; $display("    GPU_STATUS error flag is set"); end
        if (rdata[2])         begin problems++; $display("    GPU_STATUS overflow flag is set"); end
        tests++;
        if (problems != 0) begin
            fails++;
            $display("FAIL  %s", name);
        end else begin
            $display("pass  %s", name);
        end
        reset_counts();
    endtask

    task automatic expect_int(input string name, input int got, input int want);
        tests++;
        if (got != want) begin
            fails++;
            $display("FAIL  %s: got %0d, expected %0d", name, got, want);
        end else begin
            $display("pass  %s", name);
        end
    endtask

    function automatic int count_colour(input logic [15:0] c);
        int n = 0;
        for (int y = 0; y < H; y++)
            for (int x = 0; x < W; x++)
                if (pixel(x, y) === c) n++;
        return n;
    endfunction

    // A rectangle [xa,xb) x [ya,yb) must be covered exactly once by the
    // triangles it is cut into. The expectation is set here WITHOUT the
    // reference rasteriser, so it also checks the fill rule itself.
    task automatic expect_rect_once(input int xa, input int ya, input int xb, input int yb,
                                    input logic [15:0] bg);
        for (int y = 0; y < H; y++)
            for (int x = 0; x < W; x++) begin
                automatic bit in = (x >= xa && x < xb && y >= ya && y < yb);
                exp_cnt[y][x] = in ? 1 : 0;
                if (!in) exp_px[y][x] = bg;
                // inside: colour was set by cmd_tri's own model; the count is the independent part
            end
    endtask

    task automatic rect_two_tris(input int xa, input int ya, input int xb, input int yb, input bit other_diag,
                                 input int rot);
        // corners a(xa,ya) b(xb,ya) c(xb,yb) d(xa,yb)
        int px [4];
        int py [4];
        px[0] = xa; py[0] = ya; px[1] = xb; py[1] = ya; px[2] = xb; py[2] = yb; px[3] = xa; py[3] = yb;
        cmd_clear(16'h0000);
        check("  (clear)");
        if (!other_diag) begin
            // a-c diagonal: triangle a b c with its vertex order rotated by `rot`,
            // then a d c, which is wound the other way
            automatic int i0 = rot % 3, i1 = (rot + 1) % 3, i2 = (rot + 2) % 3;
            cmd_tri(px[i0], py[i0], px[i1], py[i1], px[i2], py[i2], 16'hF800);
            cmd_tri(px[0], py[0], px[3], py[3], px[2], py[2], 16'h07E0);
        end else begin
            cmd_tri(px[1], py[1], px[2], py[2], px[3], py[3], 16'hF800);     // b c d
            cmd_tri(px[3], py[3], px[0], py[0], px[1], py[1], 16'h07E0);     // d a b
        end
        expect_rect_once(xa, ya, xb, yb, 16'h0000);
    endtask

    task automatic rect_fan(input int xa, input int ya, input int xb, input int yb, input int mx, input int my);
        cmd_clear(16'h0000);
        check("  (clear)");
        cmd_tri(xa, ya, xb, ya, mx, my, 16'hF800);
        cmd_tri(mx, my, xb, yb, xb, ya, 16'h07E0);      // wound the other way
        cmd_tri(xb, yb, xa, yb, mx, my, 16'h001F);
        cmd_tri(xa, ya, mx, my, xa, yb, 16'hFFE0);      // wound the other way
        expect_rect_once(xa, ya, xb, yb, 16'h0000);
    endtask

    // Own xorshift32 generator: the same sequence on every simulator and run.
    int unsigned rng = 32'h5EED_1234;
    function automatic int rnd(input int lo, input int hi);
        rng ^= rng << 13;
        rng ^= rng >> 17;
        rng ^= rng << 5;
        return lo + int'(rng % 32'(hi - lo + 1));
    endfunction

    // ------------------------------------------------------------------
    // Tests
    // ------------------------------------------------------------------
    initial begin
        int n;
        repeat (8) @(posedge clk);
        rst = 1'b0;
        reset_counts();

        // ---------------- normal triangle ----------------
        cmd_clear(16'h0000);
        check("clear (sanity: existing CLEAR still works)");
        cmd_tri(60, 20, 250, 90, 100, 200, 16'hF800);
        check("normal triangle matches the reference, every pixel written once");
        // |(190)(180) - (70)(40)| / 2 = 15700; pixel-centre sampling lands within a perimeter's worth of that
        expect_int("normal triangle draws a plausible number of pixels (area 15700)",
                   (count_colour(16'hF800) > 15550 && count_colour(16'hF800) < 15850) ? 1 : 0, 1);
        for (int y = 0; y < H; y++) for (int x = 0; x < W; x++) snap[y][x] = pixel(x, y);

        // ---------------- reversed winding ----------------
        cmd_clear(16'h0000);
        check("  (clear)");
        cmd_tri(100, 200, 250, 90, 60, 20, 16'hF800);
        check("reversed winding matches the reference");
        n = 0;
        for (int y = 0; y < H; y++) for (int x = 0; x < W; x++) if (pixel(x, y) !== snap[y][x]) n++;
        expect_int("reversed winding is pixel-identical to the forward triangle", n, 0);

        // ---------------- hand-computed coverage ----------------
        cmd_clear(16'h0000);
        check("  (clear)");
        cmd_tri(0, 0, 10, 0, 0, 10, 16'hF800);
        check("right triangle (0,0)(10,0)(0,10)");
        expect_int("right triangle covers exactly 45 pixels", count_colour(16'hF800), 45);
        n = 0;
        for (int y = 0; y < 10; y++)
            for (int x = 0; x < 10; x++)
                if ((pixel(x, y) === 16'hF800) != (x + y <= 8)) n++;
        expect_int("right triangle rows are 9,8,..,1 pixels from x = 0", n, 0);
        cmd_tri(10, 0, 10, 10, 0, 10, 16'h07E0);
        check("complementary triangle (10,0)(10,10)(0,10)");
        expect_int("complementary triangle covers exactly 55 pixels", count_colour(16'h07E0), 55);
        expect_int("shared hypotenuse: first triangle keeps its 45 pixels (no overdraw)", count_colour(16'hF800), 45);

        // ---------------- shared edges: no cracks, no double coverage ----------------
        rect_two_tris(40, 30, 200, 170, 1'b0, 0);  check("rectangle split on a-c diagonal: each pixel exactly once");
        rect_two_tris(40, 30, 200, 170, 1'b1, 0);  check("rectangle split on b-d diagonal: each pixel exactly once");
        rect_two_tris(7, 3, 318, 236, 1'b0, 1);    check("odd-sized rectangle, rotated vertex order: each pixel exactly once");
        rect_two_tris(100, 100, 101, 101, 1'b0, 2); check("1x1 rectangle: exactly one pixel, once");
        rect_two_tris(0, 0, 320, 240, 1'b1, 0);    check("full-screen rectangle from two triangles: each pixel exactly once");
        rect_fan(20, 10, 300, 230, 133, 71);       check("4-triangle fan around an interior point: each pixel exactly once");
        rect_fan(0, 0, 37, 229, 1, 228);           check("thin fan with slivers: each pixel exactly once");
        for (int i = 0; i < 12; i++) begin
            automatic int xa = rnd(0, 300), ya = rnd(0, 220);
            automatic int xb = rnd(xa + 2, 320), yb = rnd(ya + 2, 240);
            rect_fan(xa, ya, xb, yb, rnd(xa + 1, xb - 1), rnd(ya + 1, yb - 1));
            check($sformatf("random fan %0d: each pixel exactly once", i));
        end

        // ---------------- offscreen coordinates ----------------
        cmd_clear(16'h0000);
        check("  (clear)");
        cmd_tri(-50, -30, 100, 50, -20, 200, 16'hF800);      check("partly off the left/top edge");
        cmd_tri(300, 100, 400, 120, 310, 300, 16'h07E0);     check("partly off the right/bottom edge");
        cmd_tri(-100, 120, 420, 60, 160, 500, 16'h001F);     check("crossing three screen edges");
        cmd_tri(400, 10, 500, 20, 450, 100, 16'hFFFF);       check("entirely right of the screen: nothing drawn");
        cmd_tri(-10, -10, -5, -100, -200, -3, 16'hFFFF);     check("entirely above/left of the screen: nothing drawn");
        cmd_tri(10, 300, 100, 260, 50, 400, 16'hFFFF);       check("entirely below the screen: nothing drawn");
        cmd_tri(-1000, -1000, 3000, -1000, -1000, 3000, 16'h8410);
        check("huge triangle covering the whole screen");
        expect_int("huge triangle fills all 76800 pixels", count_colour(16'h8410), W * H);
        cmd_tri(-32768, -32768, 32767, -32768, 32767, 32767, 16'hF81F);
        check("extreme coordinates (-32768 / 32767), no arithmetic overflow");
        cmd_tri(32767, 32767, -32768, 32767, -32768, -32768, 16'h07FF);
        check("extreme coordinates, other half-plane and winding");
        cmd_tri(-32768, 100, 32767, 105, 32767, 104, 16'hFFE0);
        check("extreme thin sliver across the screen");
        cmd_tri(-32768, -32768, 32767, -32768, 0, 32767, 16'h1234);
        check("extreme wedge");

        // ---------------- degenerate (zero area) ----------------
        cmd_tri(5, 5, 5, 5, 5, 5, 16'hFFFF);                         check("degenerate: three identical points draw nothing");
        cmd_tri(10, 10, 10, 10, 50, 60, 16'hFFFF);                   check("degenerate: two identical points draw nothing");
        cmd_tri(0, 0, 100, 100, 200, 200, 16'hFFFF);                 check("degenerate: collinear diagonal draws nothing");
        cmd_tri(10, 50, 300, 50, 150, 50, 16'hFFFF);                 check("degenerate: collinear horizontal draws nothing");
        cmd_tri(20, 0, 20, 239, 20, 100, 16'hFFFF);                  check("degenerate: collinear vertical draws nothing");
        cmd_tri(-32768, -32768, 0, 0, 32767, 32767, 16'hFFFF);       check("degenerate: collinear at extreme coordinates draws nothing");

        // ---------------- clip rectangle, ordering, busy ----------------
        cmd_clear(16'h0000);
        check("  (clear)");
        cmd_clip(50, 40, 200, 150);
        cmd_tri(10, 10, 310, 120, 60, 230, 16'hF800);
        check("triangle honours the CLIP rectangle");
        cmd_clip(0, 0, W - 1, H - 1);
        cmd_tri(30, 30, 200, 60, 90, 180, 16'h07E0);
        cmd_rect(80, 50, 60, 60, 16'h001F);
        cmd_tri(100, 40, 160, 120, 60, 120, 16'hFFFF);
        @(negedge clk);
        expect_int("GPU_STATUS busy is set while a triangle is queued or drawing", int'(rdata[0]), 1);
        check("commands queued behind a triangle run in order (tri, rect, tri)");

        // back-pressure: far more words than the 512-word FIFO holds
        cmd_clear(16'h0000);
        for (int i = 0; i < 300; i++)
            cmd_tri(rnd(0, 319), rnd(0, 239), rnd(0, 319), rnd(0, 239), rnd(0, 319), rnd(0, 239), 16'(rnd(1, 65535)));
        check("300 triangles pushed back to back through a full FIFO");

        // ---------------- random triangles against the reference ----------------
        cmd_clear(16'h0000);
        check("  (clear)");
        n = fails;
        for (int i = 0; i < 400; i++) begin
            automatic int m = i % 10;
            automatic int lo_x = (m < 7) ? -60 : (m < 9) ? -400 : -32768;
            automatic int hi_x = (m < 7) ? 380 : (m < 9) ? 720 : 32767;
            automatic int lo_y = (m < 7) ? -60 : (m < 9) ? -400 : -32768;
            automatic int hi_y = (m < 7) ? 300 : (m < 9) ? 640 : 32767;
            cmd_tri(rnd(lo_x, hi_x), rnd(lo_y, hi_y), rnd(lo_x, hi_x), rnd(lo_y, hi_y),
                    rnd(lo_x, hi_x), rnd(lo_y, hi_y), 16'(rnd(1, 65535)));
            check($sformatf("random triangle %0d", i));
        end

        // ---------------- malformed head word ----------------
        // [23:16] is reserved and must be 0: the command is consumed whole (4 words),
        // draws nothing and reports the error; the next command still runs.
        push({8'h20, 8'h01, 16'hFFFF});
        push({16'd10, 16'd10});
        push({16'd10, 16'd200});
        push({16'd200, 16'd100});
        wait_idle();
        expect_int("reserved flag bits set: GPU_STATUS error is raised", int'(rdata[1]), 1);
        n = 0;
        for (int y = 0; y < H; y++) for (int x = 0; x < W; x++) n += wr_cnt[y][x];
        expect_int("reserved flag bits set: nothing is drawn", n + oob_writes, 0);
        @(negedge clk); re = 1'b1;          // reading GPU_STATUS clears the error flag
        @(negedge clk); re = 1'b0;
        // different vertices from the rejected one, so nothing left over from it can pass as correct
        cmd_tri(300, 30, 250, 220, 150, 90, 16'h07E0);
        check("the command after a rejected triangle is decoded and drawn correctly");

        $display("");
        $display("%0d checks, %0d failed", tests, fails);
        if (fails == 0) $display("ALL TESTS PASSED");
        else            $display("TESTS FAILED");
        $finish;
    end
endmodule
