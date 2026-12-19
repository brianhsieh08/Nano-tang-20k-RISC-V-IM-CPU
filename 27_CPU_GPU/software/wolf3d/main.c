/* ===========================================================================
 *  main.c -- wolf3d on the integrated CPU + 2D Tiny GPU (board entry point)
 * ---------------------------------------------------------------------------
 *  The only file that touches hardware besides draw_gpu.c.  Each frame:
 *
 *    1. take every byte the PC sent since last frame out of the receive
 *       queue (uart_rx_fifo.sv holds 512) and hand it to input.c
 *    2. run the game for as many 1/60 s ticks as really passed
 *       (input.c knows this from the controller bridge's clock)
 *    3. draw the frame into the back buffer, wait for vertical blank, swap
 *
 *  Game rules: game.c.  Drawing: render.c.  Input protocol: input.h.
 *  Controller: tools/pad_bridge.py.  Keyboard also works (any serial
 *  terminal): w/s walk, a/d strafe, arrow keys turn, space fire, r restart.
 * ==========================================================================*/
#include "gpu.h"
#include "game.h"
#include "input.h"
#include "render.h"

/* ---- the CPU's own UART window (banner only; see 19_CPU/CPU.sv) --------- */
#define UART_DATA_REG 0x10000000u
#define UART_STAT_REG 0x10000004u

static game_t     game;
static in_state_t input;

static void putc_(char c)
{
    while (REG32(UART_STAT_REG) & 1u)
        ;
    REG8(UART_DATA_REG) = (uint8_t)c;
}

static void puts_(const char *s)
{
    while (*s)
        putc_(*s++);
}

/* --- diagnostics: hex output for the per-16-frame status line ---------- */
static void puthex(uint32_t v, int digits)
{
    static const char hx[] = "0123456789ABCDEF";

    while (digits--)
        putc_(hx[(v >> (digits * 4)) & 0xFu]);
}

/* "F u<underflow> s<status> r<rx_unread>"
 *   u  display line underflow count, saturating (SYS_STATUS[15:8]); non-zero
 *      means the scan-out did not get its framebuffer line in time
 *   s  GPU_STATUS bits (1 busy, 2 error, 4 FIFO overflow); reading clears them
 *   r  bytes sitting unread in the UART receive queue                        */
static void status_line(void)
{
    uint32_t sy = gpu_sys();
    uint32_t st = gpu_status();
    uint32_t rs = REG32(GPU_RX_STATUS);

    putc_('F');
    putc_(' '); putc_('u'); puthex((sy >> 8) & 0xFFu, 2);
    putc_(' '); putc_('s'); puthex(st & 7u, 1);
    putc_(' '); putc_('r'); puthex((rs >> 16) & 0xFFFFu, 4);
    putc_('\n');
}

static void wolf3d_main(void)
{
    /* Wait until SDRAM init and both PLLs are up before touching the GPU. */
    while ((gpu_sys() & (GPU_SYS_INIT | GPU_SYS_PLL)) !=
           (GPU_SYS_INIT | GPU_SYS_PLL))
        ;

    gpu_reg_write(GPU_REG_LAYER_CTRL, 0x01);    /* bitmap layer on */
    gpu_bg_color(0x0000);
    gpu_wait_idle();

    puts_("\n=== wolf3d ===\n");
    puts_("controller: py 27_CPU_GPU/tools/pad_bridge.py\n");
    puts_("keyboard: wasd move, arrow keys turn, space fire, r restart\n");

    render_init();
    in_init(&input);
    game_reset(&game);

    for (;;) {
        static uint32_t frame_no;
        int guard = 0, ticks, k;
        g_input_t in;

        /* Frame-rate probe: one status line on the UART every 16 frames. */
        if ((++frame_no & 15u) == 0)
            status_line();

        /* 1. input: drain the queue (bounded, in case bytes keep arriving) */
        while (guard++ < 600 && (REG32(GPU_RX_STATUS) & RX_ST_VALID))
            in_byte(&input, REG8(GPU_RX_DATA));

        /* 2. game time */
        ticks = in_frame_ticks(&input);
        for (k = 0; k < ticks; k++) {
            in_tick(&input, &in);
            game_tick(&game, &in);
        }

        /* 3. draw, then show it at the next vertical blank */
        render_frame(&game);
        gpu_wait_vblank();
        gpu_swap();
        gpu_wait_idle();
    }
}

int main(void)
{
    wolf3d_main();
    return 0;
}
