#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "driver/rmt_tx.h"
#include "driver/rmt_encoder.h"
#include "dshot_esc_encoder.h"
#include "driver/gpio.h"

#define ESC_GPIO     18
#define SENSOR_GPIO  4

#define DSHOT_RES_HZ 40000000
#define DSHOT_BAUD   600000

#define PULSES_REV      30
#define DSHOT_PERIOD_US 1000    // refresco DShot: 1 kHz
#define DEBOUNCE_US     200     // filtra ruido mecánico del sensor

// -------- SECUENCIA DE ESCALONES A PROBAR --------
// Ajusta estos valores de throttle según tu rango útil (THR_MIN..THR_MAX real)
static const uint16_t STEPS[] = { 100, 300, 600, 900, 1200, 1500, 1800 };
#define N_STEPS        (sizeof(STEPS) / sizeof(STEPS[0]))

#define STEP_DURATION_MS 5000   // cuánto se mantiene cada escalón (debe llegar a estabilizarse)
#define REST_DURATION_MS 3000   // pausa a throttle=0 entre escalones, para que el motor frene
#define SAMPLE_MS        20     // periodo de muestreo de RPM (50 Hz, más fino que tu PID)

static const char *TAG = "OPENLOOP";
static portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;

// -------- SENSOR --------
static volatile int pulse_cnt = 0;
static volatile int64_t last_edge_us = 0;

static void IRAM_ATTR sensor_isr(void *arg)
{
    int64_t now = esp_timer_get_time();
    if (now - last_edge_us > DEBOUNCE_US) {
        portENTER_CRITICAL_ISR(&mux);
        pulse_cnt++;
        portEXIT_CRITICAL_ISR(&mux);
        last_edge_us = now;
    }
}

// -------- RMT / DSHOT --------
static rmt_channel_handle_t esc_chan = NULL;
static rmt_encoder_handle_t esc_enc  = NULL;
static volatile uint16_t throttle_val = 0;

static void dshot_refresh_cb(void *arg)
{
    static dshot_esc_throttle_t frame = { .telemetry_req = false };
    static rmt_transmit_config_t tx_cfg = { .loop_count = 0 };

    portENTER_CRITICAL(&mux);
    frame.throttle = throttle_val;
    portEXIT_CRITICAL(&mux);

    rmt_transmit(esc_chan, esc_enc, &frame, sizeof(frame), &tx_cfg);
}

static void set_throttle(uint16_t val)
{
    portENTER_CRITICAL(&mux);
    throttle_val = val;
    portEXIT_CRITICAL(&mux);
}

// Mide RPM durante window_ms y también imprime CSV + Teleplot
static float medir_rpm(uint32_t window_ms, int64_t t0_us, uint16_t thr_actual, int paso_idx)
{
    portENTER_CRITICAL(&mux);
    pulse_cnt = 0;
    portEXIT_CRITICAL(&mux);

    vTaskDelay(pdMS_TO_TICKS(window_ms));

    portENTER_CRITICAL(&mux);
    int pulsos = pulse_cnt;
    portEXIT_CRITICAL(&mux);

    float rpm = (pulsos * 60000.0f) / (PULSES_REV * window_ms);
    int64_t t_ms = (esp_timer_get_time() - t0_us) / 1000;

    // Línea CSV para capturar con `idf.py monitor > log.txt` y luego parsear en MATLAB
    // formato: CSV,paso,t_ms,throttle,rpm
    printf("CSV,%d,%lld,%u,%.2f\n", paso_idx, t_ms, thr_actual, rpm);

    // Líneas para ver en vivo en Teleplot (arrastra thr sobre rpm si quieres verlas juntas)
    printf(">rpm:%.1f\n", rpm);
    printf(">thr:%u\n", thr_actual);

    return rpm;
}

void app_main(void)
{
    // -------- Sensor --------
    gpio_config_t io_conf = {
        .pin_bit_mask = (1ULL << SENSOR_GPIO),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .intr_type = GPIO_INTR_POSEDGE
    };
    gpio_config(&io_conf);
    gpio_install_isr_service(0);
    gpio_isr_handler_add(SENSOR_GPIO, sensor_isr, NULL);

    // -------- RMT: se crea y habilita una sola vez --------
    rmt_tx_channel_config_t tx_config = {
        .clk_src = RMT_CLK_SRC_DEFAULT,
        .gpio_num = ESC_GPIO,
        .mem_block_symbols = 64,
        .resolution_hz = DSHOT_RES_HZ,
        .trans_queue_depth = 4,
    };
    ESP_ERROR_CHECK(rmt_new_tx_channel(&tx_config, &esc_chan));

    dshot_esc_encoder_config_t enc_config = {
        .resolution = DSHOT_RES_HZ,
        .baud_rate = DSHOT_BAUD,
        .post_delay_us = 50,
    };
    ESP_ERROR_CHECK(rmt_new_dshot_esc_encoder(&enc_config, &esc_enc));
    ESP_ERROR_CHECK(rmt_enable(esc_chan));

    // -------- Timer de refresco DShot (1 kHz constante) --------
    const esp_timer_create_args_t timer_args = {
        .callback = &dshot_refresh_cb,
        .name = "dshot_refresh"
    };
    esp_timer_handle_t dshot_timer;
    ESP_ERROR_CHECK(esp_timer_create(&timer_args, &dshot_timer));
    ESP_ERROR_CHECK(esp_timer_start_periodic(dshot_timer, DSHOT_PERIOD_US));

    // -------- Armado del ESC --------
    set_throttle(0);
    ESP_LOGI(TAG, "Armando ESC...");
    vTaskDelay(pdMS_TO_TICKS(3000));

    ESP_LOGI(TAG, "Iniciando secuencia de %d escalones", (int)N_STEPS);
    printf("CSV,paso,t_ms,throttle,rpm\n"); // encabezado para el CSV

    for (int i = 0; i < N_STEPS; i++) {
        uint16_t step_val = STEPS[i];

        // -------- Reposo: motor a throttle=0, dejar que frene por completo --------
        set_throttle(0);
        int64_t t_rest0 = esp_timer_get_time();
        uint32_t elapsed = 0;
        while (elapsed < REST_DURATION_MS) {
            medir_rpm(SAMPLE_MS, t_rest0, 0, -1); // paso=-1 marca "reposo" en el CSV
            elapsed = (esp_timer_get_time() - t_rest0) / 1000;
        }

        // -------- Escalón: aplicar throttle fijo y medir la respuesta --------
        ESP_LOGI(TAG, "Escalon %d: throttle=%u", i, step_val);
        set_throttle(step_val);
        int64_t t0 = esp_timer_get_time(); // referencia de tiempo para ESTE escalón
        elapsed = 0;
        while (elapsed < STEP_DURATION_MS) {
            medir_rpm(SAMPLE_MS, t0, step_val, i);
            elapsed = (esp_timer_get_time() - t0) / 1000;
        }
    }

    // -------- Fin: apagar motor --------
    set_throttle(0);
    ESP_LOGI(TAG, "Secuencia terminada. Motor detenido.");

    while (1) {
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}