// ============================================================================
//  tri_span -- flat triangle -> one horizontal pixel span per scan line
// ----------------------------------------------------------------------------
//  LOCAL ADDITION. This file is not part of upstream fpt/tang-tiny-gpu; it was
//  added for the 2D triangle command (TRI, 0x20, GPU3D = 0) of gpu.sv.
//
//  WHAT IT DOES
//  Takes three screen-space vertices (signed 16-bit integer pixel coordinates,
//  y down) and produces, for every scan line the triangle touches inside the
//  clip rectangle, the inclusive pixel range [span_x0, span_x1] that is inside
//  the triangle. gpu.sv writes each span with its existing rectangle writer
//  (S_RECT_BURST), so SDRAM bursts, byte masks, DRAW_BASE, the 8bpp mode and
//  busy signalling are all the ones FILL_RECT already uses.
//
//  COVERAGE RULE (what makes neighbouring triangles fit without cracks)
//  A pixel (px, py) is sampled at its centre (px + 1/2, py + 1/2). With the
//  triangle wound so that its doubled area is positive, the edge function of
//  the edge A -> B is
//        E(P) = (Bx - Ax)(Py - Ay) - (By - Ay)(Px - Ax)
//  and the centre is inside when E > 0 for all three edges. A centre exactly
//  on an edge (E = 0) is inside only if that edge is a TOP edge (dy = 0,
//  dx > 0) or a LEFT edge (dy < 0): the top-left rule. A shared edge runs in
//  opposite directions in its two triangles, the two edge functions are exact
//  negatives of each other, and exactly one of the two directions is top-left,
//  so every centre on a shared edge belongs to exactly one triangle: no gap
//  and no pixel drawn twice.
//
//  All arithmetic is exact integer arithmetic on doubled coordinates
//  (F = 2E, sampled at 2px + 1, 2py + 1), so there is no rounding anywhere.
//
//  WINDING, ZERO AREA
//  The doubled area  (x1-x0)(y2-y0) - (y1-y0)(x2-x0)  is computed first.
//  Zero: nothing is emitted. Negative: every edge is used in the opposite
//  direction (its dx, dy negated), which is the same triangle wound the other
//  way, so both windings give the identical picture.
//
//  COORDINATE LIMITS AND WIDTHS (no input can overflow)
//    vertex coordinate        signed 16 bit         -32768 .. 32767  (all values legal)
//    dx, dy = B - A           signed 17 bit         -65535 .. 65535
//    doubled sample offset    signed 18 bit         2*px + 1 - 2*Ax, px in 0..319
//                                                   -65533 .. 66175
//    one product              signed 36 bit         |.| <= 65535 * 66175 < 2^33
//    edge function F          signed 36 bit         |.| <  2^34 (+1 for the rule)
//    per-pixel / per-line step signed 18 bit        -2*dy, 2*dx: -131070 .. 131070
//  Samples are only ever taken inside the clip rectangle, which gpu.sv keeps
//  inside 0..319 x 0..239, so off-screen vertices cost nothing and can never
//  cause a write outside the framebuffer.
//
//  TIMING
//  ~16 clocks of set-up (8 multiplications through one shared 18x18
//  multiplier), then one clock per pixel scanned on each line, from the left
//  edge of the clipped bounding box to the end of the span.
//
//  HANDSHAKE
//    start       1 clock, with x0..y2 valid, only while busy = 0
//    busy        1 from the clock after start until the last span was taken
//    span_valid  held with span_y / span_x0 / span_x1 until span_ready = 1
// ============================================================================
module tri_span (
    input  logic               clk,
    input  logic               rst,
    input  logic               start,
    input  logic signed [15:0] x0, y0, x1, y1, x2, y2,
    input  logic [8:0]         cx0, cx1,       // clip rectangle, inclusive (cx0 > cx1: nothing)
    input  logic [7:0]         cy0, cy1,
    output logic               busy,
    output logic               span_valid,
    output logic [7:0]         span_y,
    output logic [8:0]         span_x0,
    output logic [8:0]         span_x1,
    input  logic               span_ready
);
    typedef enum logic [3:0] {
        T_IDLE,
        T_AREA0, T_AREA1, T_AREA2, T_AREA3,     // doubled area: sign = winding, zero = skip
        T_EDGE0, T_EDGE1, T_EDGE2, T_EDGE3,     // one edge function at the first sample, x3
        T_ROW, T_SCAN, T_EMIT, T_NEXT
    } tstate_t;
    tstate_t st;

    // Vertices. They are rotated (v0 <- v1 <- v2 <- v0) after each edge, so the
    // edge being set up is always v0 -> v1.
    logic signed [15:0] vx [3];
    logic signed [15:0] vy [3];

    // ---------------------------------------------------------------- bounding box, clipped
    // Pixel px can only be inside if xmin <= px <= xmax - 1 (its centre is at px + 1/2).
    logic signed [15:0] xmin, xmax, ymin, ymax;
    logic signed [16:0] bx_lo, bx_hi, by_lo, by_hi;
    logic               box_empty;
    always_comb begin
        xmin = (vx[0] < vx[1]) ? vx[0] : vx[1];  if (vx[2] < xmin) xmin = vx[2];
        xmax = (vx[0] > vx[1]) ? vx[0] : vx[1];  if (vx[2] > xmax) xmax = vx[2];
        ymin = (vy[0] < vy[1]) ? vy[0] : vy[1];  if (vy[2] < ymin) ymin = vy[2];
        ymax = (vy[0] > vy[1]) ? vy[0] : vy[1];  if (vy[2] > ymax) ymax = vy[2];
        bx_lo = (17'(xmin) > $signed({8'b0, cx0})) ? 17'(xmin) : $signed({8'b0, cx0});
        bx_hi = (17'(xmax) - 17'sd1 < $signed({8'b0, cx1})) ? 17'(xmax) - 17'sd1 : $signed({8'b0, cx1});
        by_lo = (17'(ymin) > $signed({9'b0, cy0})) ? 17'(ymin) : $signed({9'b0, cy0});
        by_hi = (17'(ymax) - 17'sd1 < $signed({9'b0, cy1})) ? 17'(ymax) - 17'sd1 : $signed({9'b0, cy1});
        box_empty = bx_lo > bx_hi || by_lo > by_hi;
    end
    logic [8:0] xs, xe;         // scanned columns, inclusive (inside the clip rectangle)
    logic [7:0] ys, ye;         // scanned lines, inclusive
    logic       empty;

    // ---------------------------------------------------------------- shared multiplier
    logic signed [17:0] ma, mb;
    logic signed [35:0] prod, acc;
    always_ff @(posedge clk) prod <= ma * mb;

    // ---------------------------------------------------------------- edge set-up
    logic               neg;                        // doubled area < 0: use every edge reversed
    logic signed [16:0] dx_raw, dy_raw, dx_n, dy_n; // v0 -> v1, after the winding correction
    logic signed [16:0] d_x, d_y;                   // registered copy for the second product
    always_comb begin
        dx_raw = 17'(vx[1]) - 17'(vx[0]);
        dy_raw = 17'(vy[1]) - 17'(vy[0]);
        dx_n   = neg ? -dx_raw : dx_raw;
        dy_n   = neg ? -dy_raw : dy_raw;
    end
    logic               top_left;
    logic signed [35:0] f_new, area;
    assign top_left = d_y < 0 || (d_y == 0 && d_x > 0);
    // inside  <=>  F > 0, or F = 0 on a top-left edge  <=>  F - (top_left ? 0 : 1) >= 0
    assign f_new    = acc - prod - 36'(!top_left);
    assign area     = acc - prod;

    // Edge functions (already biased by the rule), at the first sample of the current line
    // and at the sample being scanned; and their steps for one pixel right / one line down.
    logic signed [35:0] f_row [3];
    logic signed [35:0] f_cur [3];
    logic signed [17:0] step_x [3];
    logic signed [17:0] step_y [3];
    logic [1:0]         edge_i;

    // ---------------------------------------------------------------- scan
    logic [8:0] px, xl, xr;
    logic [7:0] py;
    logic       seen;
    logic       in_tri;
    assign in_tri = !f_cur[0][35] && !f_cur[1][35] && !f_cur[2][35];

    assign busy       = st != T_IDLE;
    assign span_valid = st == T_EMIT;
    assign span_y     = py;
    assign span_x0    = xl;
    assign span_x1    = xr;

    always_ff @(posedge clk) begin
        if (rst) begin
            st <= T_IDLE;
        end else begin
            unique case (st)
                T_IDLE: if (start) begin
                    vx[0] <= x0; vy[0] <= y0;
                    vx[1] <= x1; vy[1] <= y1;
                    vx[2] <= x2; vy[2] <= y2;
                    st    <= T_AREA0;
                end

                // doubled area = (x1 - x0)(y2 - y0) - (y1 - y0)(x2 - x0)
                T_AREA0: begin
                    ma    <= 18'(17'(vx[1]) - 17'(vx[0]));
                    mb    <= 18'(17'(vy[2]) - 17'(vy[0]));
                    xs    <= 9'(bx_lo);
                    xe    <= 9'(bx_hi);
                    ys    <= 8'(by_lo);
                    ye    <= 8'(by_hi);
                    empty <= box_empty;
                    st    <= T_AREA1;
                end
                T_AREA1: begin
                    ma <= 18'(17'(vy[1]) - 17'(vy[0]));
                    mb <= 18'(17'(vx[2]) - 17'(vx[0]));
                    st <= T_AREA2;
                end
                T_AREA2: begin
                    acc <= prod;
                    st  <= T_AREA3;
                end
                T_AREA3: begin
                    neg    <= area[35];
                    edge_i <= 2'd0;
                    // zero area (a line or a point), or nothing of it inside the clip rectangle
                    st     <= (area == 36'sd0 || empty) ? T_IDLE : T_EDGE0;
                end

                // F at the first sample (xs, ys):  dx (2 ys + 1 - 2 Ay) - dy (2 xs + 1 - 2 Ax)
                T_EDGE0: begin
                    ma  <= 18'(dx_n);
                    mb  <= 18'sd1 + $signed({9'b0, ys, 1'b0}) - $signed({vy[0][15], vy[0], 1'b0});
                    d_x <= dx_n;
                    d_y <= dy_n;
                    st  <= T_EDGE1;
                end
                T_EDGE1: begin
                    ma <= 18'(d_y);
                    mb <= 18'sd1 + $signed({8'b0, xs, 1'b0}) - $signed({vx[0][15], vx[0], 1'b0});
                    st <= T_EDGE2;
                end
                T_EDGE2: begin
                    acc <= prod;
                    st  <= T_EDGE3;
                end
                T_EDGE3: begin
                    f_row[0]  <= f_new;             f_row[1]  <= f_row[0];   f_row[2]  <= f_row[1];
                    step_x[0] <= -18'(d_y) <<< 1;   step_x[1] <= step_x[0];  step_x[2] <= step_x[1];
                    step_y[0] <=  18'(d_x) <<< 1;   step_y[1] <= step_y[0];  step_y[2] <= step_y[1];
                    vx[0] <= vx[1]; vx[1] <= vx[2]; vx[2] <= vx[0];
                    vy[0] <= vy[1]; vy[1] <= vy[2]; vy[2] <= vy[0];
                    edge_i <= edge_i + 2'd1;
                    py     <= ys;
                    st     <= (edge_i == 2'd2) ? T_ROW : T_EDGE0;
                end

                // one line: walk right from xs until the span has ended (or the box has)
                T_ROW: begin
                    f_cur <= f_row;
                    px    <= xs;
                    seen  <= 1'b0;
                    st    <= T_SCAN;
                end
                T_SCAN: begin
                    if (in_tri) begin
                        if (!seen) xl <= px;
                        xr   <= px;
                        seen <= 1'b1;
                    end
                    if ((seen && !in_tri) || px == xe) begin
                        // a line of a convex shape has one span: the first outside pixel after it ends the line
                        st <= (seen || in_tri) ? T_EMIT : T_NEXT;
                    end else begin
                        px <= px + 9'd1;
                        for (int i = 0; i < 3; i++) f_cur[i] <= f_cur[i] + 36'(step_x[i]);
                    end
                end
                T_EMIT: if (span_ready) st <= T_NEXT;
                T_NEXT: begin
                    if (py == ye) begin
                        st <= T_IDLE;
                    end else begin
                        py <= py + 8'd1;
                        for (int i = 0; i < 3; i++) begin
                            f_row[i] <= f_row[i] + 36'(step_y[i]);
                            f_cur[i] <= f_row[i] + 36'(step_y[i]);
                        end
                        px   <= xs;
                        seen <= 1'b0;
                        st   <= T_SCAN;
                    end
                end
                default: st <= T_IDLE;
            endcase
        end
    end
endmodule
