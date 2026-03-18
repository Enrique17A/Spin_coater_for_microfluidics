#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "driver/rmt_tx.h"
#include "driver/rmt_encoder.h"
#include "dshot_esc_encoder.h"
#include "driver/gpio.h"
#include "esp_rom_sys.h"

// -------------------- CONFIG --------------------
#define ESC_GPIO 18
#define SENSOR_GPIO 4

#define DSHOT_RESOLUTION_HZ 40000000   // 40 MHz
#define DSHOT_MODE 600000              // DSHOT600

#define MOTOR_THROTTLE 400             // prueba segura (sube si no arranca)

#define PULSES_PER_REV 10              // tu disco: 10 huecos

static const char *TAG = "DSHOT_RPM";

// -------------------- VARIABLES --------------------
volatile int pulse_count = 0;

// -------------------- ISR SENSOR --------------------
static void IRAM_ATTR sensor_isr_handler(void* arg)
{
    pulse_count++;
}

// -------------------- MAIN --------------------
void app_main(void)
{
    // -------- SENSOR RPM --------
    gpio_config_t io_conf = {
        .pin_bit_mask = (1ULL << SENSOR_GPIO),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_POSEDGE
    };

    gpio_config(&io_conf);
    gpio_install_isr_service(0);
    gpio_isr_handler_add(SENSOR_GPIO, sensor_isr_handler, NULL);

    // -------- RMT CONFIG --------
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

    // -------- ENCODER DSHOT --------
    ESP_LOGI(TAG, "Instalar encoder DShot");

    rmt_encoder_handle_t dshot_encoder = NULL;

    dshot_esc_encoder_config_t encoder_config = {
        .resolution = DSHOT_RESOLUTION_HZ,
        .baud_rate = DSHOT_MODE,
        .post_delay_us = 50,
    };

    ESP_ERROR_CHECK(rmt_new_dshot_esc_encoder(&encoder_config, &dshot_encoder));

    // -------- ENABLE --------
    ESP_ERROR_CHECK(rmt_enable(esc_chan));

    rmt_transmit_config_t transmit_config = {
        .loop_count = 0   // IMPORTANTE: manual
    };

    // -------- THROTTLE --------
    dshot_esc_throttle_t throttle = {
        .throttle = 0,
        .telemetry_req = false
    };

    // -------- ARMADO ESC --------
    ESP_LOGI(TAG, "Armando ESC...");

    for (int i = 0; i < 3000; i++) // ~3 segundos
    {
        ESP_ERROR_CHECK(rmt_transmit(esc_chan, dshot_encoder, &throttle, sizeof(throttle), &transmit_config));
        ESP_ERROR_CHECK(rmt_tx_wait_all_done(esc_chan, portMAX_DELAY));
        esp_rom_delay_us(1000); // 1 ms
    }

    // -------- ARRANQUE --------
    ESP_LOGI(TAG, "Arrancando motor");
    throttle.throttle = MOTOR_THROTTLE;

    int counter = 0;

    while (1)
    {
        // -------- ENVIAR DSHOT --------
        ESP_ERROR_CHECK(rmt_transmit(esc_chan, dshot_encoder, &throttle, sizeof(throttle), &transmit_config));
        ESP_ERROR_CHECK(rmt_tx_wait_all_done(esc_chan, portMAX_DELAY));

        esp_rom_delay_us(1000); // ~1 kHz

        counter++;

        // -------- CALCULAR RPM (cada 100 ms) --------
        if (counter >= 100)
        {
            int pulses = pulse_count;
            pulse_count = 0;

            int rpm = (pulses * 60) / PULSES_PER_REV * 10;

            ESP_LOGI(TAG, "RPM: %d", rpm);

            counter = 0;
        }
    }
}