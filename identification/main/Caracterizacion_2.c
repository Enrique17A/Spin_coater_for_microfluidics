/*
 * Caracterizacion.c — Identificación en lazo abierto del spin coater
 *
 *   ESP32 (ESP-IDF v5.x) + ESC DShot600 (RMT) + encoder óptico (MCPWM capture)
 *
 * Arquitectura:
 *   - esp_timer 1 kHz          -> refresca la trama DShot (el ESC necesita tramas continuas)
 *   - MCPWM capture (ISR)      -> sella cada flanco del encoder con el timer de captura (80 MHz)
 *   - esp_timer cada SAMPLE_MS -> despierta sample_task (prioridad alta): mide rpm, avanza el
 *                                 perfil de throttle y encola un registro. Este mismo esqueleto
 *                                 será luego tu lazo PID.
 *   - log_task (prioridad baja)-> imprime los registros por UART (printf no toca la temporización)
 *
 * Formato de salida (lo filtra capture.py):
 *   # comentario / metadatos
 *   H,k,t_us,seg,thr,rpm,edges        encabezado
 *   D,<k>,<t_us>,<seg>,<thr>,<rpm>,<edges>
 *   END,<drops>
 *
 * Convención temporal (ZOH, la que asume iddata en MATLAB):
 *   rpm[k] = velocidad medida en t[k]   (promedio de los flancos ocurridos en (t[k-1], t[k]])
 *   thr[k] = throttle aplicado en t[k]  (se mantiene hasta t[k+1])
 */

#include <stdio.h>
#include <stdbool.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "esp_attr.h"
#include "driver/gpio.h"
#include "driver/rmt_tx.h"
#include "driver/mcpwm_cap.h"
#include "dshot_esc_encoder.h"

/* =========================== HARDWARE =========================== */
#define ESC_GPIO            18
#define SENSOR_GPIO         4
#define PULSES_REV          30        // ranuras del disco

/* ============================ DSHOT ============================= */
#define DSHOT_RES_HZ        40000000
#define DSHOT_BAUD          600000
#define DSHOT_PERIOD_US     1000      // refresco 1 kHz
#define DSHOT_THR_MIN       48        // 48..2047 = throttle; 1..47 son COMANDOS (¡no enviarlos!)
#define DSHOT_THR_MAX       2047

/* ========================== MEDICIÓN ============================ */
#define SAMPLE_MS           10        // Ts. Debe ser divisor de todas las duraciones del perfil
#define RPM_MAX_SENSOR      20000     // rpm máxima física que esperas ver
// Rechazo de rebotes: flancos más cercanos que medio periodo a RPM_MAX_SENSOR se descartan.
// 60e6 / (20000*30) = 100 us  ->  se rechaza < 50 us  (antes tenías 200 us, que saturaba en 10 000 rpm)
#define MIN_EDGE_US         (60000000UL / ((uint32_t)RPM_MAX_SENSOR * PULSES_REV) / 2)
#define ZERO_TIMEOUT_MS     300       // sin flancos durante este tiempo => rpm = 0 (≈7 rpm mínimo)

// Estimador de rpm (con encoder ideal, MT o LAST; REV es para cuando el disco impreso no sea ideal):
//   RPM_MT   : flancos nuevos en Ts / tiempo exacto entre ellos. Retardo ≈ Ts/2.
//   RPM_LAST : solo el intervalo entre los 2 últimos flancos. Retardo ≈ 1 periodo de hueco
//              (0.67 ms a 3000 rpm). Exacto con encoder ideal; con un disco real hereda el error de cada hueco.
//   RPM_REV  : tiempo de los últimos PULSES_REV flancos (= 1 vuelta exacta). Cancela el error de posición
//              de los huecos y la excentricidad. Retardo ≈ T_vuelta/2 (5 ms a 6000 rpm).
//              Si una vuelta tarda más que REV_MAX_WIN_MS, usa menos flancos (limita el retardo).
#define RPM_MT              0
#define RPM_LAST            1
#define RPM_REV             2
#ifndef RPM_METHOD
#define RPM_METHOD          RPM_MT
#endif
#define REV_MAX_WIN_MS      50        // con 30 huecos: vuelta completa por encima de 1200 rpm
#define RING_N              32        // potencia de 2, >= PULSES_REV + 1
_Static_assert(RING_N >= PULSES_REV + 1 && (RING_N & (RING_N - 1)) == 0, "RING_N inválido");

/* ========================== SEGURIDAD =========================== */
#define THR_ABS_MAX         1150      // tope duro (~7000 rpm sin carga a 11.1 V)
#define RPM_ABORT           7500      // si se supera, rampa a 0 y fin del experimento
#define ABORT_RAMP_MS       2000      // rampa de bajada en el abort (evita regenerar de golpe hacia la fuente)
#define STOP_WAIT_MAX_MS    20000     // espera máx. a que el motor se detenga en segmentos "until_stop"

/* ========================= EXPERIMENTO ========================== */
#define EXP_STATIC    0   // escalera subida/bajada con permanencia larga -> curva estática (+ histéresis)
#define EXP_STEPS     1   // escalones pequeños ±delta alrededor de puntos de operación -> K, tau, retardo
#define EXP_PRBS      2   // PRBS alrededor de un punto de operación -> tfest/procest
#define EXP_ARRANQUE  3   // tu experimento original: escalones desde 0 con reposo

#ifndef EXPERIMENT
#define EXPERIMENT    EXP_PRBS      // <-- elige aquí el experimento
#endif

#define TELEPLOT      0   // 1 = imprime también >rpm: y >thr: (más tráfico serie)

// --- EXP_STATIC ---
#define ST_THR_START  60             // 48 = 0 %; el arranque real se verá en la curva
#define ST_THR_END    1100           // ~6000 rpm con carga a 11.1 V (estimado; ajústalo)
#define ST_THR_STEP   25             // 42 niveles x 2 sentidos x 4 s ≈ 5.6 min
#define ST_DWELL_MS   4000           // cada nivel; debe ser >> 4*tau para llegar a régimen

// --- EXP_STEPS ---
// Encima de la histéresis (580) + zona limpia (90–440). De mayor a menor.
// ≈ 3460 | 2650, 2200, 1700, 1200, 650, 450 rpm
__attribute__((unused)) static const uint16_t OP_POINTS[]   = { 580, 440, 360, 280, 200, 120,  90 };
__attribute__((unused)) static const uint16_t STEP_DELTAS[] = {  20,  22,  20,  14,  10,   8,   6 };
_Static_assert(sizeof(OP_POINTS) == sizeof(STEP_DELTAS), "OP_POINTS y STEP_DELTAS deben tener el mismo largo");
#define OP_SETTLE_MS  5000
#define STEP_HOLD_MS  3000

// --- EXP_PRBS ---
#define PRBS_BASE     300
#define PRBS_AMP      15
#define PRBS_BIT_MS   100
#define PRBS_PERIODS  2

// --- EXP_ARRANQUE ---
__attribute__((unused)) static const uint16_t ARR_STEPS[] = { 190, 340, 620, 910 };   // escalones grandes: exigen mucha corriente
#define ARR_STEP_MS   5000
#define ARR_REST_MS   3000

/* ================================================================ */

static const char *TAG = "IDENT";

/* -------------------- Perfil como lista de segmentos -------------------- */
typedef struct {
    uint16_t thr;
    uint16_t n;            // duración en muestras
    bool     until_stop;   // al terminar, seguir hasta que rpm == 0
} seg_t;

#define MAX_SEG 320   // EXP_STATIC usa ~86, EXP_PRBS ~258
static seg_t s_prof[MAX_SEG];
static int   s_nseg = 0;

static void add_seg(uint16_t thr, uint32_t ms, bool until_stop)
{
    if (s_nseg >= MAX_SEG) {
        ESP_LOGE(TAG, "MAX_SEG excedido");
        return;
    }
    s_prof[s_nseg++] = (seg_t){ .thr = thr, .n = (uint16_t)(ms / SAMPLE_MS), .until_stop = until_stop };
}

static const char *build_profile(void)
{
    s_nseg = 0;
    add_seg(0, 1000, false);                       // línea base en reposo

#if EXPERIMENT == EXP_STATIC
    for (int thr = ST_THR_START; thr <= ST_THR_END; thr += ST_THR_STEP) {
        add_seg(thr, ST_DWELL_MS, false);
    }
    for (int thr = ST_THR_END - ST_THR_STEP; thr >= ST_THR_START; thr -= ST_THR_STEP) {
        add_seg(thr, ST_DWELL_MS, false);
    }
    add_seg(0, 2000, true);
    return "static";

#elif EXPERIMENT == EXP_STEPS
    for (size_t i = 0; i < sizeof(OP_POINTS) / sizeof(OP_POINTS[0]); i++) {
        uint16_t op = OP_POINTS[i], d = STEP_DELTAS[i];
        add_seg(op,     OP_SETTLE_MS, false);
        add_seg(op + d, STEP_HOLD_MS, false);
        add_seg(op,     STEP_HOLD_MS, false);
        add_seg(op - d, STEP_HOLD_MS, false);
        add_seg(op,              STEP_HOLD_MS, false);
    }
    add_seg(0, 2000, true);
    return "steps";

#elif EXPERIMENT == EXP_PRBS
    add_seg(PRBS_BASE, OP_SETTLE_MS, false);
    uint8_t lfsr = 0x7F;                           // x^7 + x^6 + 1 (máxima longitud, 127)
    for (int i = 0; i < 127 * PRBS_PERIODS; i++) {
        uint8_t bit = ((lfsr >> 6) ^ (lfsr >> 5)) & 1;
        lfsr = ((lfsr << 1) | bit) & 0x7F;
        add_seg(bit ? PRBS_BASE + PRBS_AMP : PRBS_BASE - PRBS_AMP, PRBS_BIT_MS, false);
    }
    add_seg(PRBS_BASE, 2000, false);
    add_seg(0, 2000, true);
    return "prbs";

#elif EXPERIMENT == EXP_ARRANQUE
    for (size_t i = 0; i < sizeof(ARR_STEPS) / sizeof(ARR_STEPS[0]); i++) {
        add_seg(0, ARR_REST_MS, true);             // reposo hasta que realmente se detenga
        add_seg(ARR_STEPS[i], ARR_STEP_MS, false);
    }
    add_seg(0, 2000, true);
    return "arranque";
#else
#error "EXPERIMENT no válido"
#endif
}

/* ============================ DSHOT ============================= */
static rmt_channel_handle_t s_esc_chan = NULL;
static rmt_encoder_handle_t s_esc_enc  = NULL;
static portMUX_TYPE s_thr_mux = portMUX_INITIALIZER_UNLOCKED;
static volatile uint16_t s_throttle = 0;

static void dshot_refresh_cb(void *arg)
{
    static dshot_esc_throttle_t frame = { .telemetry_req = false };
    static const rmt_transmit_config_t tx_cfg = { .loop_count = 0 };

    portENTER_CRITICAL(&s_thr_mux);
    frame.throttle = s_throttle;
    portEXIT_CRITICAL(&s_thr_mux);

    rmt_transmit(s_esc_chan, s_esc_enc, &frame, sizeof(frame), &tx_cfg);
}

// Único punto de escritura del throttle: nunca deja pasar 1..47 (comandos DShot)
static uint16_t set_throttle(uint16_t val)
{
    if (val != 0) {
        if (val < DSHOT_THR_MIN) val = DSHOT_THR_MIN;
        if (val > THR_ABS_MAX)   val = THR_ABS_MAX;
    }
    portENTER_CRITICAL(&s_thr_mux);
    s_throttle = val;
    portEXIT_CRITICAL(&s_thr_mux);
    return val;
}

/* ===================== ENCODER: MCPWM CAPTURE ==================== */
static portMUX_TYPE s_enc_mux = portMUX_INITIALIZER_UNLOCKED;
static volatile uint32_t s_edge_cnt     = 0;   // flancos válidos acumulados
static volatile uint32_t s_last_tick    = 0;   // valor del timer de captura en el último flanco válido
static volatile uint32_t s_period_tks   = 0;   // intervalo entre los 2 últimos flancos válidos
static volatile int64_t  s_last_edge_us = 0;   // mismo instante en base esp_timer (solo para timeout)
static volatile uint32_t s_ring[RING_N];       // timestamps de los últimos RING_N flancos válidos
static uint32_t s_cap_res_hz   = 0;
static uint32_t s_min_edge_tks = 0;

static bool IRAM_ATTR on_capture(mcpwm_cap_channel_handle_t chan,
                                 const mcpwm_capture_event_data_t *ed, void *ctx)
{
    uint32_t v = ed->cap_value;
    portENTER_CRITICAL_ISR(&s_enc_mux);
    // resta sin signo: maneja el desborde del contador de 32 bits (cada ~53 s a 80 MHz)
    uint32_t dt = v - s_last_tick;
    if (s_edge_cnt == 0 || dt >= s_min_edge_tks) {
        s_period_tks = (s_edge_cnt == 0) ? 0 : dt;
        s_last_tick = v;
        s_ring[s_edge_cnt & (RING_N - 1)] = v;
        s_edge_cnt++;
        s_last_edge_us = esp_timer_get_time();
    }
    portEXIT_CRITICAL_ISR(&s_enc_mux);
    return false;   // no despertamos ninguna tarea desde aquí
}

static void encoder_init(void)
{
    mcpwm_cap_timer_handle_t cap_timer = NULL;
    mcpwm_capture_timer_config_t tcfg = {
        .group_id = 0,
        .clk_src  = MCPWM_CAPTURE_CLK_SRC_DEFAULT,   // APB 80 MHz en ESP32 / ESP32-S3
    };
    ESP_ERROR_CHECK(mcpwm_new_capture_timer(&tcfg, &cap_timer));

    mcpwm_cap_channel_handle_t cap_chan = NULL;
    mcpwm_capture_channel_config_t ccfg = {
        .gpio_num = SENSOR_GPIO,
        .prescale = 1,
        .flags.pos_edge = true,      // mismo flanco que usabas (POSEDGE)
        .flags.neg_edge = false,
    };
    ESP_ERROR_CHECK(mcpwm_new_capture_channel(cap_timer, &ccfg, &cap_chan));
    // ESP-IDF v6 eliminó flags.pull_up: el pull-up se configura aparte.
    // Es débil (~45 kΩ); mejor un pull-up externo de 4.7–10 kΩ.
    ESP_ERROR_CHECK(gpio_set_pull_mode(SENSOR_GPIO, GPIO_PULLUP_ONLY));

    mcpwm_capture_event_callbacks_t cbs = { .on_cap = on_capture };
    ESP_ERROR_CHECK(mcpwm_capture_channel_register_event_callbacks(cap_chan, &cbs, NULL));
    ESP_ERROR_CHECK(mcpwm_capture_channel_enable(cap_chan));

    ESP_ERROR_CHECK(mcpwm_capture_timer_enable(cap_timer));
    ESP_ERROR_CHECK(mcpwm_capture_timer_start(cap_timer));
    ESP_ERROR_CHECK(mcpwm_capture_timer_get_resolution(cap_timer, &s_cap_res_hz));

    s_min_edge_tks = (uint32_t)((uint64_t)s_cap_res_hz * MIN_EDGE_US / 1000000ULL);
    ESP_LOGI(TAG, "Captura: %lu Hz, rechazo < %lu us (%lu ticks)",
             (unsigned long)s_cap_res_hz, (unsigned long)MIN_EDGE_US, (unsigned long)s_min_edge_tks);
}

/*
 * Estimadores RPM_MT / RPM_LAST.
 * M/T: cuenta los flancos nuevos (M) y divide entre el tiempo EXACTO
 * entre el último flanco de esta muestra y el de la anterior (T, medido por hardware).
 * No depende de la duración real de la ventana ni de la latencia de la ISR, y su
 * resolución no está cuantizada a 60000/(PPR*Ts) rpm como el conteo puro.
 */
typedef struct {
    uint32_t prev_cnt;
    uint32_t prev_tick;
    bool     have_ref;
    uint32_t seq0;        // (RPM_REV) primer flanco válido tras el último paro
    float    rpm;
} rpm_est_t;

__attribute__((unused)) static float rpm_update_edges(rpm_est_t *e, int64_t now_us, uint32_t *edges_out)
{
    uint32_t cnt, tick, per;
    int64_t last_us;
    portENTER_CRITICAL(&s_enc_mux);
    cnt = s_edge_cnt;
    tick = s_last_tick;
    per = s_period_tks;
    last_us = s_last_edge_us;
    portEXIT_CRITICAL(&s_enc_mux);

    uint32_t dn = cnt - e->prev_cnt;
    *edges_out = dn;
    (void)per;

    if (dn > 0) {
#if RPM_METHOD == RPM_LAST
        // el periodo es válido si el flanco anterior no fue antes de un paro (have_ref) o si hubo >=2 flancos ahora
        if (per > 0 && (e->have_ref || dn >= 2)) {
            e->rpm = (60.0f * (float)s_cap_res_hz) / ((float)PULSES_REV * (float)per);
        }
#else
        if (e->have_ref) {
            uint32_t dt = tick - e->prev_tick;
            if (dt > 0) {
                e->rpm = (60.0f * (float)dn * (float)s_cap_res_hz) / ((float)PULSES_REV * (float)dt);
            }
        }
#endif
        e->prev_cnt  = cnt;
        e->prev_tick = tick;
        e->have_ref  = true;
    } else {
        // Sin flancos nuevos: el periodo actual es al menos "since", así que
        // rpm <= 60 / (PPR * since). Esto hace que la estimación caiga al frenar.
        int64_t since = now_us - last_us;
        if (!e->have_ref || since > (int64_t)ZERO_TIMEOUT_MS * 1000) {
            e->rpm = 0.0f;
            e->have_ref = false;      // al rearrancar no usar un flanco viejo como referencia
        } else if (since > 0) {
            float bound = 60.0e6f / ((float)PULSES_REV * (float)since);
            if (e->rpm > bound) e->rpm = bound;
        }
    }
    return e->rpm;
}

/*
 * Estimador "vuelta completa": rpm = 60 / T_vuelta, con T_vuelta = tiempo de los últimos
 * PULSES_REV intervalos. Como siempre entran los 30 huecos, los errores de posición de cada
 * hueco (impresión 3D) y la excentricidad del disco se cancelan exactamente.
 */
__attribute__((unused)) static float rpm_update_rev(rpm_est_t *e, int64_t now_us, uint32_t *edges_out)
{
    uint32_t ring[RING_N], cnt;
    int64_t last_us;
    portENTER_CRITICAL(&s_enc_mux);
    cnt = s_edge_cnt;
    last_us = s_last_edge_us;
    for (int i = 0; i < RING_N; i++) ring[i] = s_ring[i];
    portEXIT_CRITICAL(&s_enc_mux);

    *edges_out = cnt - e->prev_cnt;
    e->prev_cnt = cnt;

    int64_t since = now_us - last_us;
    if (cnt == 0 || since > (int64_t)ZERO_TIMEOUT_MS * 1000) {
        e->seq0 = cnt;                 // los flancos de antes del paro ya no sirven
        e->rpm = 0.0f;
        return e->rpm;
    }

    uint32_t avail = cnt - e->seq0;    // flancos desde el rearranque
    if (avail < 2) {                   // aún no hay ni un intervalo
        e->rpm = 0.0f;
        return e->rpm;
    }
    uint32_t n = avail - 1;
    if (n > PULSES_REV) n = PULSES_REV;

    const uint32_t max_win = (uint32_t)((uint64_t)s_cap_res_hz * REV_MAX_WIN_MS / 1000ULL);
    uint32_t t_last = ring[(cnt - 1) & (RING_N - 1)];
    uint32_t dt = t_last - ring[(cnt - 1 - n) & (RING_N - 1)];
    while (n > 1 && dt > max_win) {    // a baja velocidad: menos flancos para acotar el retardo
        n--;
        dt = t_last - ring[(cnt - 1 - n) & (RING_N - 1)];
    }
    float rpm = (dt > 0) ? (60.0f * (float)n * (float)s_cap_res_hz) / ((float)PULSES_REV * (float)dt) : 0.0f;

    // cota al frenar: si no hay flanco desde hace "since", el periodo actual es mayor que eso
    if (since > 0) {
        float bound = 60.0e6f / ((float)PULSES_REV * (float)since);
        if (rpm > bound) rpm = bound;
    }
    e->rpm = rpm;
    return e->rpm;
}

static inline float rpm_update(rpm_est_t *e, int64_t now_us, uint32_t *edges_out)
{
#if RPM_METHOD == RPM_REV
    return rpm_update_rev(e, now_us, edges_out);
#else
    return rpm_update_edges(e, now_us, edges_out);
#endif
}

/* ============================ LOGGING ============================ */
typedef struct {
    uint8_t  type;     // 0 = dato, 1 = fin
    uint32_t k;
    int64_t  t_us;
    int16_t  seg;
    uint16_t thr;
    float    rpm;
    uint16_t edges;
} rec_t;

static QueueHandle_t s_logq;
static volatile uint32_t s_drops = 0;

static void log_task(void *arg)
{
    rec_t r;
    while (1) {
        if (xQueueReceive(s_logq, &r, portMAX_DELAY) != pdTRUE) continue;
        if (r.type == 1) {
            printf("END,%lu\n", (unsigned long)s_drops);
            fflush(stdout);
            continue;
        }
        printf("D,%lu,%lld,%d,%u,%.2f,%u\n", (unsigned long)r.k, (long long)r.t_us,
               r.seg, r.thr, r.rpm, r.edges);
#if TELEPLOT
        printf(">rpm:%.1f\n>thr:%u\n", r.rpm, r.thr);
#endif
    }
}

/* ======================= TAREA DE MUESTREO ======================= */
static TaskHandle_t s_sample_task = NULL;
static esp_timer_handle_t s_samp_timer = NULL;

static void sample_tick_cb(void *arg)
{
    // corre en la tarea esp_timer (no ISR) -> API normal
    xTaskNotifyGive(s_sample_task);
}

static void sample_task(void *arg)
{
    rpm_est_t est = { 0 };
    int seg = 0;
    uint32_t seg_k = 0, wait_k = 0, k = 0;
    const uint32_t wait_max = STOP_WAIT_MAX_MS / SAMPLE_MS;

    uint16_t thr = set_throttle(s_prof[0].thr);
    int64_t t0 = esp_timer_get_time();
    bool running = true;
    bool aborting = false;
    uint16_t ramp_step = 1;

    while (running) {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        int64_t now = esp_timer_get_time();

        // 1) medir
        uint32_t edges;
        float rpm = rpm_update(&est, now, &edges);

        // 2) seguridad: en vez de cortar a 0 (frenado brusco + energía de vuelta a la fuente),
        //    baja el throttle en rampa durante ABORT_RAMP_MS
        if (!aborting && rpm > RPM_ABORT) {
            aborting = true;
            ramp_step = (uint16_t)(thr * SAMPLE_MS / ABORT_RAMP_MS);
            if (ramp_step < 1) ramp_step = 1;
            printf("# ABORT: rpm=%.0f > %d, rampa a 0 en %d ms\n", rpm, RPM_ABORT, ABORT_RAMP_MS);
        }
        if (aborting) {
            if (thr > DSHOT_THR_MIN + ramp_step) {
                thr = set_throttle(thr - ramp_step);
            } else {
                running = false;
            }
        }

        // 3) avanzar perfil (el throttle nuevo se aplica en este mismo instante t[k])
        if (running && !aborting && ++seg_k >= s_prof[seg].n) {
            bool hold = s_prof[seg].until_stop && rpm > 0.0f && wait_k < wait_max;
            if (hold) {
                wait_k++;
            } else {
                seg++;
                seg_k = 0;
                wait_k = 0;
                if (seg >= s_nseg) {
                    running = false;
                } else {
                    thr = set_throttle(s_prof[seg].thr);
                }
            }
        }
        if (!running) {
            thr = set_throttle(0);
        }

        // 4) registrar (no bloqueante)
        rec_t r = {
            .type = 0, .k = k++, .t_us = now - t0,
            .seg = (int16_t)(seg < s_nseg ? seg : s_nseg - 1),
            .thr = thr, .rpm = rpm, .edges = (uint16_t)edges,
        };
        if (xQueueSend(s_logq, &r, 0) != pdTRUE) s_drops++;
    }

    // Detener el timer ANTES de dejar de atender notificaciones. La tarea no se borra:
    // el callback podría estar usando su handle justo en este instante.
    esp_timer_stop(s_samp_timer);
    rec_t end = { .type = 1 };
    xQueueSend(s_logq, &end, portMAX_DELAY);
    ESP_LOGI(TAG, "Experimento terminado. Motor detenido.");
    while (1) {
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}

/* ============================== MAIN ============================= */
void app_main(void)
{
    const char *exp_name = build_profile();

    encoder_init();

    // ---- RMT / DShot ----
    rmt_tx_channel_config_t tx_config = {
        .clk_src = RMT_CLK_SRC_DEFAULT,
        .gpio_num = ESC_GPIO,
        .mem_block_symbols = 64,
        .resolution_hz = DSHOT_RES_HZ,
        .trans_queue_depth = 4,
    };
    ESP_ERROR_CHECK(rmt_new_tx_channel(&tx_config, &s_esc_chan));
    dshot_esc_encoder_config_t enc_config = {
        .resolution = DSHOT_RES_HZ,
        .baud_rate = DSHOT_BAUD,
        .post_delay_us = 50,
    };
    ESP_ERROR_CHECK(rmt_new_dshot_esc_encoder(&enc_config, &s_esc_enc));
    ESP_ERROR_CHECK(rmt_enable(s_esc_chan));

    const esp_timer_create_args_t dshot_args = { .callback = dshot_refresh_cb, .name = "dshot" };
    esp_timer_handle_t dshot_timer;
    ESP_ERROR_CHECK(esp_timer_create(&dshot_args, &dshot_timer));
    ESP_ERROR_CHECK(esp_timer_start_periodic(dshot_timer, DSHOT_PERIOD_US));

    // ---- Armado ----
    set_throttle(0);
    ESP_LOGI(TAG, "Armando ESC...");
    vTaskDelay(pdMS_TO_TICKS(3000));

    // ---- Logging + muestreo ----
    s_logq = xQueueCreate(256, sizeof(rec_t));
    xTaskCreate(log_task, "log", 4096, NULL, 3, NULL);

    uint32_t total = 0;
    for (int i = 0; i < s_nseg; i++) total += s_prof[i].n;
    printf("# exp=%s Ts_ms=%d ppr=%d rpm_method=%s nseg=%d dur_s=%.1f\n",
           exp_name, SAMPLE_MS, PULSES_REV, RPM_METHOD == RPM_REV ? "rev" : (RPM_METHOD == RPM_LAST ? "last" : "mt"),
           s_nseg, total * SAMPLE_MS / 1000.0f);
    printf("H,k,t_us,seg,thr,rpm,edges\n");

    xTaskCreate(sample_task, "sample", 4096, NULL, configMAX_PRIORITIES - 2, &s_sample_task);

    const esp_timer_create_args_t samp_args = { .callback = sample_tick_cb, .name = "sample" };
    ESP_ERROR_CHECK(esp_timer_create(&samp_args, &s_samp_timer));
    ESP_ERROR_CHECK(esp_timer_start_periodic(s_samp_timer, SAMPLE_MS * 1000));
}