/*
 * display.h — 128x128 SH1107 OLED over I2C (GME128128-01-IIC) with its own framebuffer.
 *
 * Drawing happens in memory (display_clear, display_text, ...) and display_flush() then sends the
 * full frame (2 KB, ~50 ms at 400 kHz). Call it ONLY from the interface task, never from the loop.
 */
#pragma once

#include <stdbool.h>
#include "esp_err.h"

#define DISP_W  128
#define DISP_H  128

esp_err_t display_init(void);
void display_flush(void);

void display_clear(void);
void display_pixel(int x, int y, bool on);
void display_fill_rect(int x, int y, int w, int h, bool on);
void display_rect(int x, int y, int w, int h, bool on);
void display_hline(int x, int y, int w, bool on);

// Text in the 5x7 font (6x8 cell) scaled by "scale". inv = dark text on a lit background.
void display_text(int x, int y, const char *s, int scale, bool inv);
int  display_text_width(const char *s, int scale);
void display_text_center(int y, const char *s, int scale, bool inv);
void display_text_right(int x_right, int y, const char *s, int scale, bool inv);
