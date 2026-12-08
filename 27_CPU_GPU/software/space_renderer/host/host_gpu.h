// host_gpu.h -- stand-ins for the gpu.h calls main.cpp makes, for the PC test.
// They draw into an image (host_fb) with the same triangle rule as the GPU,
// and ard_getc() reads from a queue the test fills instead of the Arduino.
#pragma once
#include <stdint.h>

void gpu_clear(uint16_t color);
void gpu_triangle(int x0, int y0, int x1, int y1, int x2, int y2, uint16_t color);
void gpu_line(int x0, int y0, int x1, int y1, uint16_t color);
int  ard_getc();

extern uint16_t host_fb[240][320];
extern long host_words;                         // GPU command words a frame would need
void host_ard_push(const uint8_t* bytes, int n); // queue bytes "from the Arduino"
int  host_save_png(const char* path);
