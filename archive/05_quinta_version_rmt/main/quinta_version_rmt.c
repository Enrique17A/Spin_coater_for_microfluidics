#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "driver/rmt_tx.h"
#include "dshot_esc_encoder.h"
#include "driver/rmt_encoder.h"

#define ESC_GPIO 18
#define DSHOT_RESOLUTION_HZ 40000000   // 40 MHz

#define DSHOT_MODE 600000              // DSHOT600
#define MOTOR_THROTTLE 100            // <<< VELOCIDAD FIJA (0-2047)

static const char *TAG = "DSHOT_TEST";

void app_main(void)
{
    ESP_LOGI(TAG, "Crear canal RMT");

    rmt_channel_handle_t esc_chan = NULL;

    rmt_tx_channel_config_t tx_config = {
        .clk_src = RMT_CLK_SRC_DEFAULT,
        .gpio_num = ESC_GPIO,
        .mem_block_symbols = 64,
        .resolution_hz = DSHOT_RESOLUTION_HZ,
        .trans_queue_depth = 4,
    };

    ESP_ERROR_CHECK(rmt_new_tx_channel(&tx_config, &esc_chan));

    ESP_LOGI(TAG, "Instalar encoder DShot");

    rmt_encoder_handle_t dshot_encoder = NULL;

    dshot_esc_encoder_config_t encoder_config = {
        .resolution = DSHOT_RESOLUTION_HZ,
        .baud_rate = DSHOT_MODE,
        .post_delay_us = 50,
    };

    ESP_ERROR_CHECK(rmt_new_dshot_esc_encoder(&encoder_config, &dshot_encoder));

    ESP_LOGI(TAG, "Habilitar canal RMT");
    ESP_ERROR_CHECK(rmt_enable(esc_chan));

    rmt_transmit_config_t transmit_config = {
        .loop_count = -1   // repetir continuamente
    };

    dshot_esc_throttle_t throttle = {
        .throttle = 0,
        .telemetry_req = false
    };

    ESP_LOGI(TAG, "Armando ESC...");
    ESP_ERROR_CHECK(rmt_transmit(esc_chan, dshot_encoder, &throttle, sizeof(throttle), &transmit_config));

    vTaskDelay(pdMS_TO_TICKS(3000));   // tiempo de armado típico

    ESP_LOGI(TAG, "Arrancando motor");

    throttle.throttle = MOTOR_THROTTLE;

    ESP_ERROR_CHECK(rmt_disable(esc_chan));
    ESP_ERROR_CHECK(rmt_enable(esc_chan));

    ESP_ERROR_CHECK(rmt_transmit(esc_chan, dshot_encoder, &throttle, sizeof(throttle), &transmit_config));

    while (1) {
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}