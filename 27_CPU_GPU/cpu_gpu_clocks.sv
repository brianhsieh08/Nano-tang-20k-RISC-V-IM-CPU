// ============================================================================
//  cpu_gpu_clocks -- clock and reset generation for the CPU + Tiny GPU system
// ----------------------------------------------------------------------------
//  This module is NEW. It does not modify anything in 19_CPU/ or
//  third_party/tang-tiny-gpu/. It reproduces, signal for signal, the clock tree
//  that the upstream rtl/gowin/top_core.sv builds (see its header comment):
//
//    27 MHz pin --+-- rPLL (IDIV 3, FBDIV 14, ODIV 4) -> clk_ser  126.0 MHz
//                 |                                       |
//                 |                                       +-- CLKDIV /5 -> clk_pix 25.2 MHz
//                 |
//                 +-- rPLL (IDIV 3, FBDIV 7, ODIV 8, DYN_DA_EN true)
//                        |-> clk_sys   63.0 MHz   (CPU, GPU command/register
//                        |                         logic, SDRAM controller)
//                        +-> CLKOUTP   phase-shifted copy of clk_sys, driven
//                            through an ODDR by the top level to make the
//                            physical SDRAM clock (180 deg with PSDA = 0).
//
//  The CPU's own PLL (23_SDRAM/gowin_rpll.v -> "Gowin_rPLL", driven from
//  19_CPU/cpu_fpga_top.sv) is NOT instantiated here. That PLL plus the HDMI
//  PLL (24_HDMI/gowin_hdmi_pll.sv) plus the two GPU PLLs would be four PLLs
//  on a device with two (PLLL1 / PLLR1 on GW2AR-LV18QN88C8/I7), so the CPU is
//  moved into the GPU's clk_sys domain instead. See GPU_extension.md section 4.
//
//  Two clock domains exist in the integrated system:
//    clk_sys : CPU, GPU command/register logic, GPU SDRAM arbiter + controller,
//              fb_line line composer, UART.
//    clk_pix : video timing, TMDS encoder, fb_line line buffer read port.
//  The only crossings are the ones the GPU already had (fb_line's request
//  toggle and its dual-clock line buffer). Nothing new crosses a domain here.
// ============================================================================

module cpu_gpu_clocks (
    input  logic clk_27m,    // 27 MHz board oscillator, pin 4 on Tang Nano 20K
    input  logic rst_req,    // asynchronous reset request, active high

    output logic clk_sys,    // 63 MHz system / SDRAM controller clock
    output logic clk_pix,    // 25.2 MHz pixel clock
    output logic clk_ser,    // 126 MHz TMDS serialiser clock
    output logic clk_sdram,  // system PLL CLKOUTP, only used by the ODDR in the top

    output logic rst_sys,     // clk_sys domain reset, active high
    output logic rst_pix,     // clk_pix domain reset, active high
    output logic pll_locked,  // both PLLs locked
    output logic pll_ser_lock,  // serialiser PLL locked (pixel clock source)
    output logic pll_sys_lock   // system PLL locked (CPU/SDRAM clock source)
);

    logic pll_ser_locked;
    logic pll_sys_locked;

    // ------------------------------------------------------------------
    // Serialiser PLL: 126 MHz (unchanged from top_core.sv)
    // ------------------------------------------------------------------
    rPLL #(
        .FCLKIN     ("27"),
        .IDIV_SEL   (2),        // /3
        .FBDIV_SEL  (13),       // x14  -> 126 MHz
        .ODIV_SEL   (4),        // VCO = 504 MHz
        .DEVICE     ("GW2AR-18C")
    ) u_pll_ser (
        .CLKIN    (clk_27m),
        .CLKOUT   (clk_ser),
        .LOCK     (pll_ser_locked),
        .CLKOUTP  (),
        .CLKOUTD  (),
        .CLKOUTD3 (),
        .RESET    (1'b0),
        .RESET_P  (1'b0),
        .CLKFB    (1'b0),
        .FBDSEL   (6'b0),
        .IDSEL    (6'b0),
        .ODSEL    (6'b0),
        .PSDA     (4'b0),
        .DUTYDA   (4'b0),
        .FDLY     (4'b0)
    );

    // ------------------------------------------------------------------
    // System PLL: 63 MHz + phase-shifted copy for the SDRAM clock.
    // With DYN_DA_EN = "true" the PLL takes CLKOUTP's edges from the ports:
    //   PSDA   = position of the RISING edge  (1/16 period steps)
    //   DUTYDA = ABSOLUTE position of the FALLING edge (not a duty amount)
    // so duty = (DUTYDA - PSDA) / 16. The GPU design resets MEM_CLK (PSDA) to 0
    // and drives DUTYDA = PSDA + 8 (upstream mem_test.sv: clk_duty =
    // clk_phase + 4'd8) to keep 50 % duty. DUTYDA MUST therefore be 8 here.
    // DUTYDA == PSDA puts both edges at the same position: CLKOUTP collapses,
    // the SDRAM never sees a clock, every read returns the pulled-up DQ bus
    // (0xFFFF_FFFF) and the display is solid white.
    // ------------------------------------------------------------------
    rPLL #(
        .FCLKIN      ("27"),
        .IDIV_SEL    (2),       // /3
        .FBDIV_SEL   (4),       // x5  -> 45 MHz  (timing test; 54 MHz = FBDIV_SEL 5, 63 = 6)
        .ODIV_SEL    (8),       // VCO = 360 MHz
        .DYN_DA_EN   ("true"),
        .DEVICE      ("GW2AR-18C")
    ) u_pll_sys (
        .CLKIN    (clk_27m),
        .CLKOUT   (clk_sys),
        .CLKOUTP  (clk_sdram),
        .LOCK     (pll_sys_locked),
        .CLKOUTD  (),
        .CLKOUTD3 (),
        .RESET    (1'b0),
        .RESET_P  (1'b0),
        .CLKFB    (1'b0),
        .FBDSEL   (6'b0),
        .IDSEL    (6'b0),
        .ODSEL    (6'b0),
        .PSDA     (4'b0),
        .DUTYDA   (4'd8),     // PSDA + 8 = 50 % duty (see comment above)
        .FDLY     (4'b0)
    );

    // ------------------------------------------------------------------
    // Pixel clock: 126 MHz / 5 = 25.2 MHz (unchanged from top_core.sv)
    // ------------------------------------------------------------------
    CLKDIV #(
        .DIV_MODE ("5")
    ) u_clkdiv (
        .HCLKIN (clk_ser),
        .RESETN (pll_ser_locked),
        .CALIB  (1'b0),
        .CLKOUT (clk_pix)
    );

    // ------------------------------------------------------------------
    // Count pll_ser_locked stability on clk_sys (guaranteed running) to break
    // the clk_pix <-> pll_ser_locked deadlock: CLKDIV needs pll_ser_locked to
    // start clk_pix, but rst_pix needed clk_pix edges to deassert.
    logic [3:0] pll_ser_stable_cnt;
    always_ff @(posedge clk_sys or negedge pll_ser_locked) begin
        if (!pll_ser_locked) pll_ser_stable_cnt <= 4'h0;
        else if (pll_ser_stable_cnt != 4'hF) pll_ser_stable_cnt <= pll_ser_stable_cnt + 4'h1;
    end
    // NOTE: use a continuous assign, NOT a declaration initializer.
    // `logic x = expr;` at module scope is a one-time procedural init in SV,
    // which slang elaborates as undriven (1'x) -> yosys folds rst_pix to const 1.
    logic pll_ser_stable;
    assign pll_ser_stable = &pll_ser_stable_cnt;

    // rst_pix: asserted when pll_ser_locked low, released after stability count,
    // synchronised to clk_pix domain.
    logic [2:0] rst_pix_sync;
    always_ff @(posedge clk_pix or negedge pll_ser_locked) begin
        if (!pll_ser_locked) rst_pix_sync <= 3'b111;
        else               rst_pix_sync <= {rst_pix_sync[1:0], ~pll_ser_stable | rst_req};
    end
    assign rst_pix = rst_pix_sync[2];

    logic [3:0] rst_sys_sync;
    always_ff @(posedge clk_sys or negedge pll_sys_locked) begin
        if (!pll_sys_locked) rst_sys_sync <= 4'hF;
        else               rst_sys_sync <= {rst_sys_sync[2:0], rst_req};
    end
    assign rst_sys = rst_sys_sync[3];

    assign pll_locked   = pll_ser_locked & pll_sys_locked;
    assign pll_ser_lock = pll_ser_locked;   // expose internal signal as output
    assign pll_sys_lock = pll_sys_locked;   // expose internal signal as output

endmodule
