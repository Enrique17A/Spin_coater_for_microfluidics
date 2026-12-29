/*
 * knob.c — KY-040 rotary encoder (CLK, DT, SW)
 *
 * Rotation is counted by the PCNT peripheral in quadrature (x4) with a glitch filter: no steps are lost
 * even if the interface task is busy drawing. The button is polled, with debouncing.
 */
#include "freertos/FreeRTOS.h"
#include "esp_timer.h"
#include "driver/gpio.h"
#include "driver/pulse_cnt.h"
#include "knob.h"

/* =========================== HARDWARE =========================== */
#define KNOB_PIN_CLK        25        // "CLK" or "A"
#define KNOB_PIN_DT         26        // "DT"  or "B"
#define KNOB_PIN_SW         27        // button, to GND when pressed
#define KNOB_COUNTS_DETENT  4         // edges per detent (KY-040: 4). If each detent advances 2, set 2... or 1 if it advances 4.
#define KNOB_REVERSE        0         // 1 if turning right decreases instead of increasing

#define KNOB_FAST_MS        60        // detents closer together than this => "fast"
#define KNOB_DEBOUNCE_N     2         // equal consecutive readings needed to accept the button
#define KNOB_LONG_MS        800

static pcnt_unit_handle_t s_unit = NULL;
static int s_last = 0;
static int s_acc = 0;
static int64_t s_last_detent_us = 0;

void knob_init(void)
{
    pcnt_unit_config_t ucfg = { .low_limit = -10000, .high_limit = 10000 };
    ESP_ERROR_CHECK(pcnt_new_unit(&ucfg, &s_unit));

    pcnt_glitch_filter_config_t fcfg = { .max_glitch_ns = 1000 };
    ESP_ERROR_CHECK(pcnt_unit_set_glitch_filter(s_unit, &fcfg));

    pcnt_channel_handle_t ch_a = NULL, ch_b = NULL;
    pcnt_chan_config_t a_cfg = { .edge_gpio_num = KNOB_PIN_CLK, .level_gpio_num = KNOB_PIN_DT };
    pcnt_chan_config_t b_cfg = { .edge_gpio_num = KNOB_PIN_DT,  .level_gpio_num = KNOB_PIN_CLK };
    ESP_ERROR_CHECK(pcnt_new_channel(s_unit, &a_cfg, &ch_a));
    ESP_ERROR_CHECK(pcnt_new_channel(s_unit, &b_cfg, &ch_b));

    // x4 quadrature decoding (same as the ESP-IDF rotary_encoder example)
    ESP_ERROR_CHECK(pcnt_channel_set_edge_action(ch_a, PCNT_CHANNEL_EDGE_ACTION_DECREASE, PCNT_CHANNEL_EDGE_ACTION_INCREASE));
    ESP_ERROR_CHECK(pcnt_channel_set_level_action(ch_a, PCNT_CHANNEL_LEVEL_ACTION_KEEP, PCNT_CHANNEL_LEVEL_ACTION_INVERSE));
    ESP_ERROR_CHECK(pcnt_channel_set_edge_action(ch_b, PCNT_CHANNEL_EDGE_ACTION_INCREASE, PCNT_CHANNEL_EDGE_ACTION_DECREASE));
    ESP_ERROR_CHECK(pcnt_channel_set_level_action(ch_b, PCNT_CHANNEL_LEVEL_ACTION_KEEP, PCNT_CHANNEL_LEVEL_ACTION_INVERSE));

    // The KY-040 usually has 10 kΩ pull-ups on CLK/DT; the internal ones do no harm
    ESP_ERROR_CHECK(gpio_set_pull_mode(KNOB_PIN_CLK, GPIO_PULLUP_ONLY));
    ESP_ERROR_CHECK(gpio_set_pull_mode(KNOB_PIN_DT,  GPIO_PULLUP_ONLY));

    ESP_ERROR_CHECK(pcnt_unit_enable(s_unit));
    ESP_ERROR_CHECK(pcnt_unit_clear_count(s_unit));
    ESP_ERROR_CHECK(pcnt_unit_start(s_unit));

    gpio_config_t sw = {
        .pin_bit_mask = 1ULL << KNOB_PIN_SW,
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
    };
    ESP_ERROR_CHECK(gpio_config(&sw));
}

int knob_get_steps(bool *fast)
{
    int cnt = 0;
    pcnt_unit_get_count(s_unit, &cnt);
    s_acc += cnt - s_last;
    s_last = cnt;
    if (cnt > 5000 || cnt < -5000) {      // far from the counter limit
        pcnt_unit_clear_count(s_unit);
        s_last = 0;
    }

    int det = s_acc / KNOB_COUNTS_DETENT;
    s_acc -= det * KNOB_COUNTS_DETENT;

    bool f = false;
    if (det != 0) {
        int64_t now = esp_timer_get_time();
        f = (now - s_last_detent_us) < (int64_t)KNOB_FAST_MS * 1000 || det > 1 || det < -1;
        s_last_detent_us = now;
    }
    if (fast) *fast = f;
    return KNOB_REVERSE ? -det : det;
}

btn_event_t knob_get_button(void)
{
    static bool stable = false;        // true = pressed
    static int same = 0;
    static int64_t t_down = 0;
    static bool long_sent = false;

    bool raw = gpio_get_level(KNOB_PIN_SW) == 0;
    int64_t now = esp_timer_get_time();

    if (raw != stable) {
        if (++same >= KNOB_DEBOUNCE_N) {
            stable = raw;
            same = 0;
            if (stable) {                    // just pressed
                t_down = now;
                long_sent = false;
            } else if (!long_sent) {         // just released
                return BTN_SHORT;
            }
        }
    } else {
        same = 0;
        if (stable && !long_sent && now - t_down >= (int64_t)KNOB_LONG_MS * 1000) {
            long_sent = true;
            return BTN_LONG;
        }
    }
    return BTN_NONE;
}
