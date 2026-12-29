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

#define PULSES_REV   30

#define THR_MIN 100
#define THR_MAX 1800

#define WIN_MS          100     // ventana de medición RPM / periodo del PID
#define DSHOT_PERIOD_US 1000    // refresco DShot: 1 kHz (independiente del PID)
#define DEBOUNCE_US     200     // filtra rebotes/ruido mecánico del sensor

static const char *TAG = "SPIN_PID";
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
static volatile uint16_t throttle_val = 0;   // valor compartido, solo lectura/escritura atómica de 16 bits

// Se ejecuta cada DSHOT_PERIOD_US en la tarea de esp_timer.
// Transmite SIEMPRE, sin tocar el canal (nada de disable/enable aquí).
static void dshot_refresh_cb(void *arg)
{
    static dshot_esc_throttle_t frame = { .telemetry_req = false };
    static rmt_transmit_config_t tx_cfg = { .loop_count = 0 }; // un solo frame por llamada

    portENTER_CRITICAL(&mux);
    frame.throttle = throttle_val;
    portEXIT_CRITICAL(&mux);

    rmt_transmit(esc_chan, esc_enc, &frame, sizeof(frame), &tx_cfg);
}

// -------- PID --------
static float kp = 0.65f, ki = 0.40f, kd = 0.0f;
static float integral = 0, prev_error = 0, d_filt = 0;
static int rpm_ref = 700;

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

    // -------- RMT: se crea y habilita UNA sola vez --------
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

    // -------- Timer de refresco DShot (1 kHz, constante, nunca se detiene) --------
    const esp_timer_create_args_t timer_args = {
        .callback = &dshot_refresh_cb,
        .name = "dshot_refresh"
    };
    esp_timer_handle_t dshot_timer;
    ESP_ERROR_CHECK(esp_timer_create(&timer_args, &dshot_timer));
    ESP_ERROR_CHECK(esp_timer_start_periodic(dshot_timer, DSHOT_PERIOD_US));

    // -------- Armado del ESC (throttle=0 ya se está enviando por el timer) --------
    ESP_LOGI(TAG, "Armando ESC...");
    vTaskDelay(pdMS_TO_TICKS(3000));
    ESP_LOGI(TAG, "Iniciando PID");

    int throttle_value = 600;
    throttle_val = throttle_value;

    while (1) {
        // -------- Medición de RPM --------
        portENTER_CRITICAL(&mux);
        pulse_cnt = 0;
        portEXIT_CRITICAL(&mux);

        vTaskDelay(pdMS_TO_TICKS(WIN_MS));

        portENTER_CRITICAL(&mux);
        int pulses = pulse_cnt;
        portEXIT_CRITICAL(&mux);

        float dt = WIN_MS / 1000.0f;
        float rpm = (pulses * 60000.0f) / (PULSES_REV * WIN_MS);

        // -------- PID --------
        float error = rpm_ref - rpm;

        integral += error * dt;
        if (integral > 10000)  integral = 10000;
        if (integral < -10000) integral = -10000;

        float derivative = (error - prev_error) / dt;
        d_filt = 0.2f * derivative + 0.8f * d_filt;

        float control = kp * error + ki * integral + kd * d_filt;
        throttle_value += (int)control;

        if (throttle_value > THR_MAX) throttle_value = THR_MAX;
        if (throttle_value < THR_MIN) throttle_value = THR_MIN;

        prev_error = error;

        // -------- Actualizar throttle (el timer se encarga de transmitirlo) --------
        portENTER_CRITICAL(&mux);
        throttle_val = (uint16_t)throttle_value;
        portEXIT_CRITICAL(&mux);

        ESP_LOGI(TAG, "RPM=%.1f | REF=%d | THR=%d | P=%.2f I=%.2f D=%.2f",
                 rpm, rpm_ref, throttle_value,
                 kp * error, ki * integral, kd * d_filt);
        
        printf(">pid.rpm:%.1f\n", rpm);
        printf(">pid.ref:%d\n", rpm_ref);
        printf(">pid.thr:%d\n", throttle_value);
    }
}