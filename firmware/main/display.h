/*
 * display.h — OLED SH1107 128x128 por I2C (GME128128-01-IIC) con un framebuffer propio.
 *
 * Se dibuja en memoria (display_clear, display_text, ...) y luego display_flush() envía el cuadro
 * completo (2 KB, ~50 ms a 400 kHz). Llamar SOLO desde la tarea de la interfaz, nunca desde el lazo.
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

// Texto con fuente 5x7 (celda 6x8) escalada por "scale". inv = texto apagado sobre fondo encendido.
void display_text(int x, int y, const char *s, int scale, bool inv);
int  display_text_width(const char *s, int scale);
void display_text_center(int y, const char *s, int scale, bool inv);
void display_text_right(int x_right, int y, const char *s, int scale, bool inv);
