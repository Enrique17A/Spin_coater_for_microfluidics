#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "driver/rmt_tx.h"
#include "driver/rmt_encoder.h"
#include "dshot_esc_encoder.h"
#include "driver/gpio.h"
#include <stdbool.h>

#define ESC_GPIO 18
#define SENSOR_GPIO 4

#define DSHOT_RESOLUTION_HZ 40000000
#define DSHOT_MODE 600000

#define PULSES_PER_REV 10

#define THROTTLE_MIN 100
#define THROTTLE_MAX 1800

static const char *TAG = "DSHOT_PID";

volatile int pulse_count = 0;

static void IRAM_ATTR sensor_isr_handler(void* arg)
{
    pulse_count++;
}

void app_main(void)
{
    // -------- SENSOR --------
    gpio_config_t io_conf = {
        .pin_bit_mask = (1ULL << SENSOR_GPIO),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .intr_type = GPIO_INTR_ANYEDGE
    };

    gpio_config(&io_conf);
    gpio_install_isr_service(0);
    gpio_isr_handler_add(SENSOR_GPIO, sensor_isr_handler, NULL);

    // -------- RMT --------
    rmt_channel_handle_t esc_chan = NULL;

    rmt_tx_channel_config_t tx_config = {
        .clk_src = RMT_CLK_SRC_DEFAULT,
        .gpio_num = ESC_GPIO,
        .mem_block_symbols = 64,
        .resolution_hz = DSHOT_RESOLUTION_HZ,
        .trans_queue_depth = 4,
    };

    ESP_ERROR_CHECK(rmt_new_tx_channel(&tx_config, &esc_chan));

    rmt_encoder_handle_t encoder = NULL;

    dshot_esc_encoder_config_t encoder_config = {
        .resolution = DSHOT_RESOLUTION_HZ,
        .baud_rate = DSHOT_MODE,
        .post_delay_us = 50,
    };

    ESP_ERROR_CHECK(rmt_new_dshot_esc_encoder(&encoder_config, &encoder));
    ESP_ERROR_CHECK(rmt_enable(esc_chan));

    // -------- LOOP INFINITO --------
    rmt_transmit_config_t tx_loop = {
        .loop_count = -1   // 🔥 CLAVE
    };

    dshot_esc_throttle_t throttle = {
        .throttle = 0,
        .telemetry_req = false
    };

    // -------- ARMADO ESTABLE --------
    ESP_LOGI(TAG, "ARMANDO...");
    ESP_ERROR_CHECK(rmt_transmit(esc_chan, encoder, &throttle, sizeof(throttle), &tx_loop));

    vTaskDelay(pdMS_TO_TICKS(3000));

    // -------- ARRANQUE FUERTE --------
    ESP_LOGI(TAG, "SPIN-UP...");
    throttle.throttle = 900;

    ESP_ERROR_CHECK(rmt_disable(esc_chan));
    ESP_ERROR_CHECK(rmt_enable(esc_chan));
    ESP_ERROR_CHECK(rmt_transmit(esc_chan, encoder, &throttle, sizeof(throttle), &tx_loop));

    vTaskDelay(pdMS_TO_TICKS(2000));

    // -------- CAMBIO A CONTROL MANUAL --------
    ESP_LOGI(TAG, "CONTROL PID...");

    rmt_transmit_config_t tx_once = {
        .loop_count = 0
    };

    int throttle_value = 900;
    float kp = 0.15;
    float ki = 0.03;
    float integral = 0;
    float prev_error = 0;

    int rpm_ref = 1500;
    int counter = 0;

    while (1)
    {
        throttle.throttle = throttle_value;

        ESP_ERROR_CHECK(rmt_transmit(esc_chan, encoder, &throttle, sizeof(throttle), &tx_once));
        ESP_ERROR_CHECK(rmt_tx_wait_all_done(esc_chan, portMAX_DELAY));

        esp_rom_delay_us(1000);

        counter++;

        if (counter >= 100)
        {
            int pulses = pulse_count;
            pulse_count = 0;

            int rpm = (pulses * 60) / PULSES_PER_REV * 10;

            float error = rpm_ref - rpm;

            integral += error;
            if (integral > 10000) integral = 10000;
            if (integral < -10000) integral = -10000;

            float control = kp * error + ki * integral;

            throttle_value += (int)control;

            if (throttle_value > THROTTLE_MAX) throttle_value = THROTTLE_MAX;
            if (throttle_value < THROTTLE_MIN) throttle_value = THROTTLE_MIN;

            prev_error = error;

            ESP_LOGI(TAG, "RPM=%d | THR=%d", rpm, throttle_value);

            counter = 0;
        }
    }
}