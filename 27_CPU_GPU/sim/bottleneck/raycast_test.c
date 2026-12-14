/* ---------------------------------------------------------------------------
 *  raycast_test.c -- synthetic Wolf3D hot-path workload for tb_bottleneck.sv
 *
 *  Per frame:
 *    - rc_cast: 160 DDA rays over the 16x16 map (fixed point, mul/div,
 *      texture-coordinate derivation, distance reciprocal)
 *    - 4 textured bands per wall column pushed as GPU fill_rect commands
 *    - two scaled sprites, 16 columns x 4 bands each
 *    - map traversal with rc_move and a turning camera
 *    - a runtime integer division and remainder folded into the checksum
 *    - gpu_swap
 *
 *  At the end it writes a 10-word result block to CPU 0x000F_F000 and then
 *  DONE_MAGIC; tb_bottleneck.sv polls that word, stops and prints the
 *  bottleneck report.
 *
 *  Build with sim/bottleneck/build.sh (rv32im, freestanding, links
 *  ../../software/wolf3d/raycast.c).
 * ------------------------------------------------------------------------- */
#include <stdint.h>
#include "raycast.h"
#include "gpu.h"

#ifndef FRAMES
#define FRAMES 3
#endif

#define REPORT_ADDR  0x000FF000u
#define DONE_MAGIC   0xB0771E00u

#define C_SKY        0x9D3F   /* RGB565 */
#define C_FLOOR      0x4208
#define SCREEN_W     RC_SCREEN_W
#define SCREEN_H     RC_SCREEN_H

static uint8_t  tex[8][64];
static uint16_t pal[24];

static rc_col_t cols[RC_COLS];

/* 1 = bright .. 8 = dark, from Q16.16 distance */
static int light_of(int32_t d)
{
    if (d < 0x08000) return 1;
    if (d < 0x10000) return 2;
    if (d < 0x18000) return 3;
    if (d < 0x24000) return 4;
    if (d < 0x36000) return 5;
    if (d < 0x50000) return 6;
    if (d < 0x78000) return 7;
    return 8;
}

static uint16_t shade(uint16_t c, int l)
{
    uint32_t r = (c >> 11) & 31u;
    uint32_t g = (c >>  5) & 63u;
    uint32_t b =  c        & 31u;
    uint32_t n = (uint32_t)(9 - l);          /* 1..8 */
    r = (r * n) >> 3;
    g = (g * n) >> 3;
    b = (b * n) >> 3;
    return (uint16_t)((r << 11) | (g << 5) | b);
}

static void init_assets(void)
{
    for (int t = 0; t < 8; t++) {
        for (int x = 0; x < 64; x++) {
            int v = t * 29 + x * 7 + ((x * x) >> 3);
            tex[t][x] = (uint8_t)(v & 15);
        }
    }
    for (int i = 0; i < 24; i++) {
        int r = 3 + i * 5;
        int g = 5 + i * 4;
        int b = 7 + i * 3;
        pal[i] = gpu_rgb565(r, g, b);
    }
}

/* Draw one 2-pixel wall column as four vertically stacked rects, reading the
 * tile texture at the hit coordinate and shading it by distance. */
static uint32_t draw_column(const rc_col_t *c, int x, int *rects)
{
    if (c->tile == 0)
        return 0;

    int l = light_of(c->dist);
    int t = (c->tile - 1) & 7;
    int ytop = c->ytop;
    int h = c->h;
    uint32_t acc = 0;

    const int band[5] = { 0, 16, 32, 48, 64 };

    for (int k = 0; k < 4; k++) {
        int y0 = ytop + ((band[k]     * h) >> 6);
        int y1 = ytop + ((band[k + 1] * h) >> 6);

        if (y1 <= 0 || y0 >= SCREEN_H || y1 <= y0)
            continue;
        if (y0 < 0) y0 = 0;
        if (y1 > SCREEN_H) y1 = SCREEN_H;

        int ti = (band[k] + c->tex_x) & 63;
        uint16_t col = shade(pal[(tex[t][ti] + l) & 15], l);

        gpu_fill_rect(x, y0, RC_COL_W, y1 - y0, col);
        (*rects)++;
        acc += (uint32_t)col * (uint32_t)(y1 - y0);
    }
    return acc;
}

/* Scale a sprite by distance (rc_recip -> rc_mul_fix) and draw it as a grid of
 * rects with texture sampling, like the Wolf3D sprite scaler. */
static uint32_t draw_sprite(const rc_camera_t *cam, int32_t wx, int32_t wy,
                            int sx, int *rects)
{
    int32_t dx = wx - cam->x;
    int32_t dy = wy - cam->y;
    int32_t adx = dx < 0 ? -dx : dx;
    int32_t ady = dy < 0 ? -dy : dy;
    int32_t d = adx + ady;
    if (d < 0x8000)
        d = 0x8000;

    uint32_t inv = rc_recip((uint32_t)d);
    int32_t hpx = rc_mul_fix(RC_WALL_SCALE, (int32_t)inv);   /* 300/d pixels */
    if (hpx < 4) hpx = 4;
    if (hpx > 220) hpx = 220;

    int l = light_of(d);
    int ytop = RC_HORIZON - (hpx >> 1);
    uint32_t acc = 0;

    for (int cx = 0; cx < 16; cx++) {
        int x0 = sx + cx * 2;
        if (x0 < 0 || x0 >= SCREEN_W - 1)
            continue;
        int ti = (cx * 4) & 63;

        for (int k = 0; k < 4; k++) {
            int y0 = ytop + ((k * hpx) >> 2);
            int y1 = ytop + (((k + 1) * hpx) >> 2);
            if (y1 <= 0 || y0 >= SCREEN_H || y1 <= y0)
                continue;
            if (y0 < 0) y0 = 0;
            if (y1 > SCREEN_H) y1 = SCREEN_H;

            uint16_t col = shade(pal[(tex[7][(ti + k) & 63] + l) & 15], l);
            gpu_fill_rect(x0, y0, 2, y1 - y0, col);
            (*rects)++;
            acc += (uint32_t)col * (uint32_t)(y1 - y0);
        }
    }
    return acc;
}

int main(void)
{
    init_assets();

    rc_camera_t cam;
    cam.x = 0x28000;            /* 2.5 cells */
    cam.y = 0x28000;
    cam.angle = 0;

    uint32_t checksum = 0;
    uint32_t psum = 0;
    uint32_t rect_total = 0;
    uint32_t sprite_total = 0;
    int32_t  last_div = 0, last_rem = 0;

    for (int f = 0; f < FRAMES; f++) {
        rc_cast(&rc_wolf_world, &cam, cols, RC_COLS);

        gpu_clear(C_SKY);
        gpu_fill_rect(0, RC_HORIZON, SCREEN_W, SCREEN_H - RC_HORIZON, C_FLOOR);
        rect_total++;

        int rects = 0;
        uint32_t frame_sum = 0;

        for (int i = 0; i < RC_COLS; i++)
            frame_sum += draw_column(&cols[i], i * RC_COL_W, &rects);

        /* two sprites at fixed world cells, screen x moving with the frame */
        int sx0 = 40 + ((f * 53) & 127);
        int sx1 = 150 + ((f * 31) & 63);
        int srects = 0;
        frame_sum += draw_sprite(&cam, 3 * 0x10000 + 0x8000, 6 * 0x10000 + 0x8000,
                                 sx0, &srects);
        frame_sum += draw_sprite(&cam, 9 * 0x10000 + 0x8000, 4 * 0x10000 + 0x8000,
                                 sx1, &srects);

        rect_total   += (uint32_t)rects;
        sprite_total += (uint32_t)srects;
        psum         += frame_sum;

        /* runtime divisor: forces real DIV/REM instructions (DIV_WAIT) */
        int32_t n   = RC_COLS - (f & 3);
        int32_t avg = (int32_t)frame_sum / n;
        int32_t rem = (int32_t)frame_sum % n;
        last_div = avg;
        last_rem = rem;
        checksum = checksum * 31u + (uint32_t)avg + (uint32_t)rem;

        gpu_swap();

        rc_move(&rc_wolf_world, &cam, RC_STEP, -(RC_STEP >> 1));
        cam.angle = (uint16_t)((cam.angle + 37) & (RC_ANGLE_UNITS - 1));
    }

    volatile uint32_t *rep = (volatile uint32_t *)REPORT_ADDR;
    rep[0] = 0;
    rep[1] = (uint32_t)FRAMES;
    rep[2] = (uint32_t)FRAMES * RC_COLS;
    rep[3] = (uint32_t)FRAMES * RC_COLS;
    rep[4] = rect_total;
    rep[5] = checksum;
    rep[6] = (uint32_t)last_div;
    rep[7] = (uint32_t)last_rem;
    rep[8] = psum;
    rep[9] = sprite_total;
    rep[10] = 0;
    rep[11] = 0;

    __sync_synchronize();
    rep[0] = DONE_MAGIC;

    for (;;)
        ;
    return 0;
}
