/*
 * display.c — OLED SH1107 128x128 por I2C, con la misma configuración que funcionó en el ejemplo
 * i2c_oled de ESP-IDF, pero sin LVGL: framebuffer de 2 KB + fuente 5x7.
 *
 * Formato del framebuffer (el mismo que usaba el ejemplo): páginas de 8 filas,
 *   byte = fb[(y / 8) * 128 + x],  bit = y % 8
 */
#include <string.h>
#include "esp_log.h"
#include "driver/i2c_master.h"
#include "esp_lcd_panel_io.h"
#include "esp_lcd_panel_ops.h"
#include "esp_lcd_sh1107.h"
#include "display.h"
#include "font5x7.h"

/* =========================== HARDWARE =========================== */
#define OLED_I2C_PORT       0
#define OLED_PIN_SDA        21
#define OLED_PIN_SCL        22
#define OLED_PIN_RST        -1
#define OLED_I2C_ADDR       0x3C
#define OLED_CLK_HZ         (400 * 1000)

// El ejemplo llamaba esp_lcd_panel_invert_color(panel, true) para el SH1107.
// Si ves la pantalla en negativo (fondo encendido, letras apagadas), cambia esto a 0.
#define OLED_INVERT         1
// Desplazamiento del chip (comando 0xD3). El driver usa 0x60 por defecto (pantallas 64x128).
// Para la 128x128: 0. Si queda corrida, prueba 0x20, 0x40 o 0x60.
#define OLED_OFFSET         0x00

static const char *TAG = "OLED";

static esp_lcd_panel_handle_t s_panel = NULL;
static uint8_t s_fb[DISP_W * DISP_H / 8];

esp_err_t display_init(void)
{
    i2c_master_bus_handle_t bus = NULL;
    i2c_master_bus_config_t bus_cfg = {
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .i2c_port = OLED_I2C_PORT,
        .sda_io_num = OLED_PIN_SDA,
        .scl_io_num = OLED_PIN_SCL,
        .flags.enable_internal_pullup = true,
    };
    ESP_ERROR_CHECK(i2c_new_master_bus(&bus_cfg, &bus));

    esp_lcd_panel_io_handle_t io = NULL;
    esp_lcd_panel_io_i2c_config_t io_cfg = {
        .dev_addr = OLED_I2C_ADDR,
        .scl_speed_hz = OLED_CLK_HZ,
        .transaction_timeout_ms = 1000,
        .control_phase_bytes = 1,
        .lcd_cmd_bits = 8,
        .lcd_param_bits = 8,
        .dc_bit_offset = 0,                 // SH1107
        .flags = { .disable_control_phase = 1 },
    };
    ESP_ERROR_CHECK(esp_lcd_new_panel_io_i2c(bus, &io_cfg, &io));

    esp_lcd_panel_sh1107_config_t sh1107_cfg = {
        .contrast = 128,
        .offset = OLED_OFFSET,
    };
    esp_lcd_panel_dev_config_t panel_cfg = {
        .bits_per_pixel = 1,
        .reset_gpio_num = OLED_PIN_RST,
        .vendor_config = &sh1107_cfg,
    };
    ESP_ERROR_CHECK(esp_lcd_new_panel_sh1107(io, &panel_cfg, &s_panel));
    ESP_ERROR_CHECK(esp_lcd_panel_reset(s_panel));
    ESP_ERROR_CHECK(esp_lcd_panel_init(s_panel));
    ESP_ERROR_CHECK(esp_lcd_panel_disp_on_off(s_panel, true));
    ESP_ERROR_CHECK(esp_lcd_panel_invert_color(s_panel, OLED_INVERT));

    display_clear();
    display_flush();
    ESP_LOGI(TAG, "SH1107 listo");
    return ESP_OK;
}

void display_flush(void)
{
    esp_lcd_panel_draw_bitmap(s_panel, 0, 0, DISP_W, DISP_H, s_fb);
}

void display_clear(void)
{
    memset(s_fb, 0, sizeof(s_fb));
}

void display_pixel(int x, int y, bool on)
{
    if (x < 0 || x >= DISP_W || y < 0 || y >= DISP_H) return;
    uint8_t *b = &s_fb[(y >> 3) * DISP_W + x];
    if (on) *b |=  (uint8_t)(1u << (y & 7));
    else    *b &= (uint8_t)~(1u << (y & 7));
}

void display_fill_rect(int x, int y, int w, int h, bool on)
{
    for (int j = y; j < y + h; j++)
        for (int i = x; i < x + w; i++)
            display_pixel(i, j, on);
}

void display_hline(int x, int y, int w, bool on)
{
    for (int i = x; i < x + w; i++) display_pixel(i, y, on);
}

void display_rect(int x, int y, int w, int h, bool on)
{
    display_hline(x, y, w, on);
    display_hline(x, y + h - 1, w, on);
    for (int j = y; j < y + h; j++) {
        display_pixel(x, j, on);
        display_pixel(x + w - 1, j, on);
    }
}

static void draw_char(int x, int y, char c, int scale, bool inv)
{
    if (c < FONT_FIRST || c > FONT_LAST) c = '?';
    const uint8_t *g = FONT5X7[c - FONT_FIRST];
    for (int col = 0; col < 6; col++) {
        uint8_t bits = (col < FONT_W) ? g[col] : 0;     // columna 6 = espacio entre letras
        for (int row = 0; row < 8; row++) {
            bool on = ((bits >> row) & 1) != inv;
            if (!on && !inv) continue;                  // fondo normal: no borrar lo que hay debajo
            display_fill_rect(x + col * scale, y + row * scale, scale, scale, on);
        }
    }
}

int display_text_width(const char *s, int scale)
{
    int n = (int)strlen(s);
    return n > 0 ? n * 6 * scale - scale : 0;   // sin el espacio final
}

void display_text(int x, int y, const char *s, int scale, bool inv)
{
    for (; *s; s++, x += 6 * scale) draw_char(x, y, *s, scale, inv);
}

void display_text_center(int y, const char *s, int scale, bool inv)
{
    display_text((DISP_W - display_text_width(s, scale)) / 2, y, s, scale, inv);
}

void display_text_right(int x_right, int y, const char *s, int scale, bool inv)
{
    display_text(x_right - display_text_width(s, scale), y, s, scale, inv);
}
