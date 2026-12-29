/*
 * Control_spin.c — Control de velocidad en lazo cerrado del spin coater
 *
 *   ESP32 (ESP-IDF v6.x) + ESC AM32 por DShot600 (RMT) + encoder óptico de 30 huecos (MCPWM capture)
 *
 * Lazo (cada Ts = 10 ms):
 *   receta -> generador de rampa -> r[k] -> e = r - y -> PI (ForwardEuler, igual que MATLAB)
 *          -> saturación + anti-windup -> throttle DShot -> ESC -> motor -> encoder -> y[k]
 *
 * PI diseñado en MATLAB (pidTuner sobre Gd, Ts = 0.01, IFormula = 'ForwardEuler'):
 *   C(z) = Kp + Ki*Ts/(z-1)      Kp = 0.3337 [throttle/rpm], Ki = 1.2119 [throttle/(rpm*s)]
 *   Implementación equivalente:
 *     u[k]   = Kp*e[k] + I[k]
 *     I[k+1] = I[k] + Ki*Ts*e[k]      (solo si no empuja más hacia la saturación: anti-windup)
 *
 * Estados del motor:
 *   STOP    -> throttle 0
 *   KICK    -> golpe de arranque con throttle fijo hasta que el motor gira (arranque sin sensores)
 *   RUN     -> lazo cerrado PI siguiendo la rampa
 *   FAULT   -> motor detenido por seguridad (no arranca, rpm imposible, etc.)
 *
 * Salida por UART (la captura capture.py igual que en la caracterización):
 *   # comentarios / H,cabecera / D,datos / END,descartes
 */

#include <stdio.h>
#include <stdbool.h>
#include <math.h>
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
#define PULSES_REV          30        // huecos del disco

/* ============================ DSHOT ============================= */
#define DSHOT_RES_HZ        40000000
#define DSHOT_BAUD          600000
#define DSHOT_PERIOD_US     1000      // refresco 1 kHz
#define DSHOT_THR_MIN       48        // 48..2047 = throttle; 1..47 son COMANDOS (no se envían nunca)

/* ===================== CONTROLADOR (MATLAB) ===================== */
#define SAMPLE_MS           10        // Ts del lazo (el mismo con el que se diseñó el PI)
#define TS_S                (SAMPLE_MS / 1000.0f)
#define PI_KP               0.3337f   // C.Kp
#define PI_KI               1.2119f   // C.Ki   (ForwardEuler: el integrador suma Ki*Ts*e)

/* ======================== FEEDFORWARD =========================== */
// 1 = PI + feedforward (thr = ff(ref) + Kp*e + I);  0 = solo PI (como control_01)
#define USE_FF              1

// Throttle extra por aceleración de la referencia [throttle por rpm/s] (medido en control_02_ff: 0.07–0.12)
#define FF_KACC             0.09f

// Límites del throttle mientras el lazo está activo (saturación + anti-windup)
#define THR_RUN_MIN         50        // más bajo no mantiene el giro (curva estática: ~60 -> ~176 rpm)
#define THR_RUN_MAX         720       // por encima: codo/meseta y límite de 3 A de la fuente

/* ======================= REFERENCIA / RAMPA ===================== */
#define ACCEL_DEFAULT_RPMS  1000.0f   // aceleración por defecto [rpm/s] si un paso pone 0
#define RPM_STOP_REF        150.0f    // al bajar hacia 0: por debajo de esto se corta el motor (coast)

/* ========================== ARRANQUE ============================ */
#define KICK_THR            160       // throttle del golpe de arranque
#define KICK_MIN_MS         150       // duración mínima del golpe
#define KICK_MAX_MS         1500      // si en este tiempo no gira, reintenta
#define KICK_EXIT_RPM       250.0f    // rpm a la que se considera "arrancado" y entra el PI
#define KICK_RETRIES        3         // reintentos antes de FAULT
#define STALL_MS            500       // en RUN: rpm = 0 durante este tiempo => parado, re-arranque

/* ========================== MEDICIÓN ============================ */
#define RPM_MAX_SENSOR      20000
#define MIN_EDGE_US         (60000000UL / ((uint32_t)RPM_MAX_SENSOR * PULSES_REV) / 2)   // 50 us
#define ZERO_TIMEOUT_MS     500       // sin flancos este tiempo => rpm = 0 (≈4 rpm mínimo)

// Estimador de rpm:
//   RPM_MT   : flancos en Ts / tiempo exacto entre ellos (el usado para identificar). Retardo ≈ Ts/2.
//   RPM_REV  : tiempo de la última vuelta (o de REV_MAX_WIN_MS a baja velocidad). Cancela la
//              ondulación por huecos desiguales/excentricidad. Retardo ≈ ventana/2 (≤ 25 ms).
#define RPM_MT              0
#define RPM_REV             2
#ifndef RPM_METHOD
#define RPM_METHOD          RPM_REV
#endif
#define REV_MAX_WIN_MS      50
#define RING_N              32
_Static_assert(RING_N >= PULSES_REV + 1 && (RING_N & (RING_N - 1)) == 0, "RING_N inválido");
#define MEDIAN3_FILTER      1         // 1 = mediana de 3 muestras: elimina picos de una sola muestra (+10 ms)

/* ========================== SEGURIDAD =========================== */
#define RPM_ABORT           5000.0f   // con chuck no se pasa de ~3900; más que esto = algo anda mal
#define ABORT_RAMP_MS       2000      // en FAULT/abort el throttle baja en rampa (no corte brusco)

/* ============================ RECETA ============================ */
// Cada paso: velocidad objetivo [rpm], aceleración [rpm/s] (sirve para subir y para bajar),
// y tiempo de permanencia [ms] contado DESDE QUE LA RAMPA LLEGA al objetivo.
// rpm = 0 => rampa hacia abajo y corte del motor por debajo de RPM_STOP_REF.
typedef struct {
    float    rpm;
    float    accel;
    uint32_t hold_ms;
} step_t;

// Prueba de rango completo (176 ... 3182 rpm) con distintas pendientes.
// OJO con el chuck actual: ~2950–3250 rpm es la banda de histéresis (3182 cae ahí, a propósito
// para ver cómo se comporta el lazo); ~176 rpm está en el límite inferior de giro.
static const step_t RECIPE[] = {
    { 1000.0f,  500.0f, 6000 },   // arranque y primer nivel
    {  500.0f,  300.0f, 6000 },
    {  300.0f,  200.0f, 6000 },
    {  176.0f,  100.0f, 8000 },   // mínimo
    {  800.0f,  500.0f, 6000 },
    { 1500.0f, 1000.0f, 6000 },
    { 2500.0f, 1000.0f, 6000 },
    { 3182.0f,  500.0f, 8000 },   // máximo (banda de histéresis con el chuck actual)
    { 2000.0f, 2000.0f, 6000 },   // bajada rápida
    {    0.0f, 1000.0f, 2000 },   // parada
};
#define N_STEPS ((int)(sizeof(RECIPE) / sizeof(RECIPE[0])))

#define TELEPLOT            0         // 1 = imprime también >ref: >rpm: >thr: para Teleplot

/* ================================================================ */
static const char *TAG = "SPIN";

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
static uint16_t set_throttle(int val)
{
    if (val <= 0) {
        val = 0;
    } else {
        if (val < DSHOT_THR_MIN) val = DSHOT_THR_MIN;
        if (val > THR_RUN_MAX)   val = THR_RUN_MAX;
    }
    portENTER_CRITICAL(&s_thr_mux);
    s_throttle = (uint16_t)val;
    portEXIT_CRITICAL(&s_thr_mux);
    return (uint16_t)val;
}

/* ===================== ENCODER: MCPWM CAPTURE ==================== */
static portMUX_TYPE s_enc_mux = portMUX_INITIALIZER_UNLOCKED;
static volatile uint32_t s_edge_cnt     = 0;
static volatile uint32_t s_last_tick    = 0;
static volatile int64_t  s_last_edge_us = 0;
static volatile uint32_t s_ring[RING_N];
static uint32_t s_cap_res_hz   = 0;
static uint32_t s_min_edge_tks = 0;

static volatile uint32_t s_last_period = 0;   // último periodo válido entre flancos [ticks]

static bool IRAM_ATTR on_capture(mcpwm_cap_channel_handle_t chan,
                                 const mcpwm_capture_event_data_t *ed, void *ctx)
{
    uint32_t v = ed->cap_value;
    portENTER_CRITICAL_ISR(&s_enc_mux);
    uint32_t dt = v - s_last_tick;
    // Rechaza un flanco si llega antes de la mitad del periodo anterior (flanco falso/rebote).
    // Si el periodo anterior es muy largo (motor casi parado), no se usa como referencia.
    bool ok = (s_edge_cnt == 0) ||
              (dt >= s_min_edge_tks && (s_last_period == 0 || 2u * dt >= s_last_period));
    if (ok) {
        if (s_edge_cnt != 0)
            s_last_period = (dt < s_cap_res_hz / 40u) ? dt : 0;   // < 25 ms (≈80 rpm) => válido
        s_last_tick = v;
        s_ring[s_edge_cnt & (RING_N - 1)] = v;
        s_edge_cnt++;
        s_last_edge_us = esp_timer_get_time();
    }
    portEXIT_CRITICAL_ISR(&s_enc_mux);
    return false;
}
static void encoder_init(void)
{
    mcpwm_cap_timer_handle_t cap_timer = NULL;
    mcpwm_capture_timer_config_t tcfg = {
        .group_id = 0,
        .clk_src  = MCPWM_CAPTURE_CLK_SRC_DEFAULT,
    };
    ESP_ERROR_CHECK(mcpwm_new_capture_timer(&tcfg, &cap_timer));

    mcpwm_cap_channel_handle_t cap_chan = NULL;
    mcpwm_capture_channel_config_t ccfg = {
        .gpio_num = SENSOR_GPIO,
        .prescale = 1,
        .flags.pos_edge = true,
        .flags.neg_edge = false,
    };
    ESP_ERROR_CHECK(mcpwm_new_capture_channel(cap_timer, &ccfg, &cap_chan));
    ESP_ERROR_CHECK(gpio_set_pull_mode(SENSOR_GPIO, GPIO_PULLUP_ONLY));   // además del pull-up externo de 4.7 kΩ

    mcpwm_capture_event_callbacks_t cbs = { .on_cap = on_capture };
    ESP_ERROR_CHECK(mcpwm_capture_channel_register_event_callbacks(cap_chan, &cbs, NULL));
    ESP_ERROR_CHECK(mcpwm_capture_channel_enable(cap_chan));
    ESP_ERROR_CHECK(mcpwm_capture_timer_enable(cap_timer));
    ESP_ERROR_CHECK(mcpwm_capture_timer_start(cap_timer));
    ESP_ERROR_CHECK(mcpwm_capture_timer_get_resolution(cap_timer, &s_cap_res_hz));
    s_min_edge_tks = (uint32_t)((uint64_t)s_cap_res_hz * MIN_EDGE_US / 1000000ULL);
}

/* ======================= ESTIMADOR DE RPM ======================== */
typedef struct {
    uint32_t prev_cnt;
    uint32_t prev_tick;
    bool     have_ref;
    uint32_t seq0;
    float    rpm;
} rpm_est_t;

__attribute__((unused)) static float rpm_update_mt(rpm_est_t *e, int64_t now_us)
{
    uint32_t cnt, tick;
    int64_t last_us;
    portENTER_CRITICAL(&s_enc_mux);
    cnt = s_edge_cnt;  tick = s_last_tick;  last_us = s_last_edge_us;
    portEXIT_CRITICAL(&s_enc_mux);

    uint32_t dn = cnt - e->prev_cnt;
    if (dn > 0) {
        if (e->have_ref) {
            uint32_t dt = tick - e->prev_tick;
            if (dt > 0) e->rpm = (60.0f * dn * (float)s_cap_res_hz) / ((float)PULSES_REV * dt);
        }
        e->prev_cnt = cnt;  e->prev_tick = tick;  e->have_ref = true;
    } else {
        int64_t since = now_us - last_us;
        if (!e->have_ref || since > (int64_t)ZERO_TIMEOUT_MS * 1000) {
            e->rpm = 0.0f;  e->have_ref = false;
        } else if (since > 0) {
            float bound = 60.0e6f / ((float)PULSES_REV * since);
            if (e->rpm > bound) e->rpm = bound;
        }
    }
    return e->rpm;
}

__attribute__((unused)) static float rpm_update_rev(rpm_est_t *e, int64_t now_us)
{
    uint32_t ring[RING_N], cnt;
    int64_t last_us;
    portENTER_CRITICAL(&s_enc_mux);
    cnt = s_edge_cnt;  last_us = s_last_edge_us;
    for (int i = 0; i < RING_N; i++) ring[i] = s_ring[i];
    portEXIT_CRITICAL(&s_enc_mux);

    int64_t since = now_us - last_us;
    if (cnt == 0 || since > (int64_t)ZERO_TIMEOUT_MS * 1000) {
        e->seq0 = cnt;  e->rpm = 0.0f;
        return 0.0f;
    }
    uint32_t avail = cnt - e->seq0;
    if (avail < 2) { e->rpm = 0.0f; return 0.0f; }
    uint32_t n = avail - 1;
    if (n > PULSES_REV) n = PULSES_REV;

    const uint32_t max_win = (uint32_t)((uint64_t)s_cap_res_hz * REV_MAX_WIN_MS / 1000ULL);
    uint32_t t_last = ring[(cnt - 1) & (RING_N - 1)];
    uint32_t dt = t_last - ring[(cnt - 1 - n) & (RING_N - 1)];
    while (n > 1 && dt > max_win) {
        n--;
        dt = t_last - ring[(cnt - 1 - n) & (RING_N - 1)];
    }
    float rpm = (dt > 0) ? (60.0f * n * (float)s_cap_res_hz) / ((float)PULSES_REV * dt) : 0.0f;
    if (since > 0) {
        float bound = 60.0e6f / ((float)PULSES_REV * since);
        if (rpm > bound) rpm = bound;
    }
    e->rpm = rpm;
    return rpm;
}

static inline float rpm_measure(rpm_est_t *e, int64_t now_us)
{
#if RPM_METHOD == RPM_REV
    return rpm_update_rev(e, now_us);
#else
    return rpm_update_mt(e, now_us);
#endif
}

static float median3(float a, float b, float c)
{
    if (a > b) { float t = a; a = b; b = t; }
    if (b > c) { b = c; }
    return (a > b) ? a : b;
}

/* ============================ LOGGING ============================ */
typedef struct {
    uint8_t  type;     // 0 = dato, 1 = fin, 2 = texto
    uint32_t k;
    int64_t  t_us;
    int8_t   step;
    uint8_t  mode;
    float    target;
    float    ref;
    float    rpm;
    float    rpm_raw;
    uint16_t thr;
    float    integ;
} rec_t;

static QueueHandle_t s_logq;
static volatile uint32_t s_drops = 0;
static const char *MODE_STR[] = { "STOP", "KICK", "RUN", "FAULT" };

static void log_task(void *arg)
{
    rec_t r;
    while (1) {
        if (xQueueReceive(s_logq, &r, portMAX_DELAY) != pdTRUE) continue;
        if (r.type == 1) { printf("END,%lu\n", (unsigned long)s_drops); fflush(stdout); continue; }
        printf("D,%lu,%lld,%d,%u,%.1f,%.1f,%.1f,%.1f,%u,%.1f\n",
               (unsigned long)r.k, (long long)r.t_us, r.step, r.mode,
               r.target, r.ref, r.rpm, r.rpm_raw, r.thr, r.integ);
#if TELEPLOT
        printf(">ref:%.1f\n>rpm:%.1f\n>thr:%u\n", r.ref, r.rpm, r.thr);
#endif
    }
}

/* ======================= LAZO DE CONTROL ========================= */
typedef enum { M_STOP = 0, M_KICK, M_RUN, M_FAULT } ctrl_mode_t;   // (mode_t ya existe en sys/types.h)

static TaskHandle_t       s_ctrl_task  = NULL;
static esp_timer_handle_t s_ctrl_timer = NULL;

static void ctrl_tick_cb(void *arg) { xTaskNotifyGive(s_ctrl_task); }

static inline float clampf(float x, float lo, float hi) { return x < lo ? lo : (x > hi ? hi : x); }


#if USE_FF
// Curva estática con chuck (rpm -> throttle): static_02 (prom. subida/bajada) + throttle
// medido en régimen en control_01. Interpolación lineal; fuera de rango se queda en el extremo.
static const float FF_RPM[] = {  176,  250,  300,  500,  650,  800, 1000, 1250, 1500,
                                1750, 2000, 2250, 2500, 2750, 3000, 3182, 3400 };
static const float FF_THR[] = {   67,   72,   78,   98,  116,  139,  170,  208,  247,
                                 287,  330,  368,  411,  461,  508,  533,  575 };
#define FF_N  (sizeof(FF_RPM) / sizeof(FF_RPM[0]))

static float thr_ff(float rpm)
{
    if (rpm <= FF_RPM[0])        return FF_THR[0];
    if (rpm >= FF_RPM[FF_N - 1]) return FF_THR[FF_N - 1];
    int i = 1;
    while (rpm > FF_RPM[i]) i++;                       // tramo [i-1, i]
    float f = (rpm - FF_RPM[i - 1]) / (FF_RPM[i] - FF_RPM[i - 1]);
    return FF_THR[i - 1] + f * (FF_THR[i] - FF_THR[i - 1]);
}
#else
static inline float thr_ff(float rpm) { (void)rpm; return 0.0f; }
#endif

static void ctrl_task(void *arg)
{
    rpm_est_t est = { 0 };
    float y_hist[3] = { 0 };

    ctrl_mode_t mode = M_STOP;
    int    step = 0;
    float  target = RECIPE[0].rpm;
    float  accel  = RECIPE[0].accel > 0 ? RECIPE[0].accel : ACCEL_DEFAULT_RPMS;
    float  ref    = 0.0f;            // referencia que sigue el PI (sale del generador de rampa)
    float  I      = 0.0f;            // estado del integrador [throttle]
    uint16_t thr  = 0;
    uint32_t hold_k = 0, kick_k = 0, stall_k = 0, abort_k = 0;
    int    kick_tries = 0;
    bool   reached = false;
    bool   done = false;
    uint32_t k = 0;
    const int64_t t0 = esp_timer_get_time();
    const uint32_t ramp_down_k = ABORT_RAMP_MS / SAMPLE_MS;
    uint16_t thr_at_fault = 0;

    printf("# Receta: %d pasos\n", N_STEPS);
    for (int i = 0; i < N_STEPS; i++) {
        printf("#  paso %d: %.0f rpm, %.0f rpm/s, %lu ms\n", i, RECIPE[i].rpm,
               RECIPE[i].accel, (unsigned long)RECIPE[i].hold_ms);
    }

    while (!done) {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        int64_t now = esp_timer_get_time();

        /* ---- 1) Medición ---- */
        float y_raw = rpm_measure(&est, now);
        y_hist[2] = y_hist[1];  y_hist[1] = y_hist[0];  y_hist[0] = y_raw;
        float y = MEDIAN3_FILTER ? median3(y_hist[0], y_hist[1], y_hist[2]) : y_raw;
        if (y_raw == 0.0f) y = 0.0f;   // parada real: no esperar a la mediana

        /* ---- 2) Seguridad ---- */
        if (mode != M_FAULT && y > RPM_ABORT) {
            printf("# FAULT: rpm=%.0f > %.0f\n", y, RPM_ABORT);
            mode = M_FAULT;  thr_at_fault = thr;  abort_k = 0;
        }

        /* ---- 3) Receta: avanzar de paso cuando se cumplió el tiempo de permanencia ---- */
        if (mode != M_FAULT) {
            if (reached && ++hold_k >= RECIPE[step].hold_ms / SAMPLE_MS) {
                step++;
                if (step >= N_STEPS) {
                    done = true;
                } else {
                    target  = RECIPE[step].rpm;
                    accel   = RECIPE[step].accel > 0 ? RECIPE[step].accel : ACCEL_DEFAULT_RPMS;
                    reached = false;  hold_k = 0;
                }
            }
        }

        /* ---- 4) Máquina de estados + PI ---- */
        switch (mode) {
        case M_STOP:
            thr = set_throttle(0);
            I = 0.0f;  ref = 0.0f;
            if (!done && target > 0.0f) {          // pedir giro desde parado => golpe de arranque
                mode = M_KICK;  kick_k = 0;  kick_tries = 0;
            } else if (target == 0.0f) {
                reached = true;                    // el paso "0 rpm" se cumple estando parado
            }
            break;

        case M_KICK:
            thr = set_throttle(KICK_THR);
            kick_k++;
            if (kick_k * SAMPLE_MS >= KICK_MIN_MS && y >= KICK_EXIT_RPM) {
                // Transferencia sin salto: la rampa arranca desde la velocidad medida y el
                // integrador desde el throttle actual, así el PI continúa donde quedó el golpe.
                ref = y;
                I = (float)KICK_THR - thr_ff(ref) - PI_KP * (ref - y);
                mode = M_RUN;  stall_k = 0;
            } else if (kick_k * SAMPLE_MS >= KICK_MAX_MS) {
                if (++kick_tries >= KICK_RETRIES) {
                    printf("# FAULT: el motor no arranca tras %d intentos\n", kick_tries);
                    mode = M_FAULT;  thr_at_fault = thr;  abort_k = 0;
                } else {
                    printf("# reintento de arranque %d\n", kick_tries);
                    kick_k = 0;
                }
            }
            break;

        case M_RUN: {
            // Generador de rampa: la referencia avanza hacia el objetivo a "accel" rpm/s
            float dr = clampf(target - ref, -accel * TS_S, accel * TS_S);
            ref += dr;
            if (!reached && fabsf(target - ref) < 1e-3f) { ref = target; reached = true; hold_k = 0; }

            // Parada: con objetivo 0, al bajar de RPM_STOP_REF se corta (coast) y se pasa a STOP
            if (target == 0.0f && ref <= RPM_STOP_REF) {
                thr = set_throttle(0);  I = 0.0f;
                mode = M_STOP;  reached = true;  hold_k = 0;
                break;
            }

            // PI discreto ForwardEuler (idéntico a C de MATLAB) con anti-windup por integración condicional
            float e = ref - y;
            float u = thr_ff(ref) + (USE_FF ? FF_KACC * (dr / TS_S) : 0.0f) + PI_KP * e + I;
            float u_sat = clampf(u, (float)THR_RUN_MIN, (float)THR_RUN_MAX);
            bool sat_hi = (u > THR_RUN_MAX) && (e > 0.0f);
            bool sat_lo = (u < THR_RUN_MIN) && (e < 0.0f);
            if (!sat_hi && !sat_lo) {
                I += PI_KI * TS_S * e;
            }
            thr = set_throttle((int)lroundf(u_sat));

            // Detección de parada (stall): pidiendo giro pero sin flancos => re-arranque
            if (y == 0.0f && ref > 0.0f) {
                if (++stall_k * SAMPLE_MS >= STALL_MS) {
                    printf("# motor detenido en RUN: re-arranque\n");
                    mode = M_KICK;  kick_k = 0;  kick_tries = 0;
                }
            } else {
                stall_k = 0;
            }
            break;
        }

        case M_FAULT:
        default:
            // Rampa del throttle a 0 (evita frenazo y energía de vuelta a la fuente) y fin
            abort_k++;
            if (abort_k >= ramp_down_k) {
                thr = set_throttle(0);
                done = true;
            } else {
                thr = set_throttle((int)(thr_at_fault * (1.0f - (float)abort_k / ramp_down_k)));
                if (thr < DSHOT_THR_MIN) thr = set_throttle(0);
            }
            break;
        }

        /* ---- 5) Registro ---- */
        rec_t r = {
            .type = 0, .k = k++, .t_us = now - t0, .step = (int8_t)(step < N_STEPS ? step : N_STEPS - 1),
            .mode = (uint8_t)mode, .target = target, .ref = ref, .rpm = y, .rpm_raw = y_raw,
            .thr = thr, .integ = I,
        };
        if (xQueueSend(s_logq, &r, 0) != pdTRUE) s_drops++;
    }

    set_throttle(0);
    esp_timer_stop(s_ctrl_timer);
    printf("# fin de receta (modo final: %s)\n", MODE_STR[mode]);
    rec_t end = { .type = 1 };
    xQueueSend(s_logq, &end, portMAX_DELAY);
    while (1) vTaskDelay(pdMS_TO_TICKS(1000));
}

/* ============================== MAIN ============================= */
void app_main(void)
{
    encoder_init();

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

    set_throttle(0);
    ESP_LOGI(TAG, "Armando ESC...");
    vTaskDelay(pdMS_TO_TICKS(3000));

    s_logq = xQueueCreate(256, sizeof(rec_t));
    xTaskCreate(log_task, "log", 4096, NULL, 3, NULL);

    printf("# ctrl Ts_ms=%d Kp=%.4f Ki=%.4f thr=[%d,%d] rpm_method=%s median3=%d\n",
           SAMPLE_MS, PI_KP, PI_KI, THR_RUN_MIN, THR_RUN_MAX,
           RPM_METHOD == RPM_REV ? "rev" : "mt", MEDIAN3_FILTER);
    printf("H,k,t_us,step,mode,target,ref,rpm,rpm_raw,thr,integ\n");

    xTaskCreate(ctrl_task, "ctrl", 4096, NULL, configMAX_PRIORITIES - 2, &s_ctrl_task);

    const esp_timer_create_args_t ctrl_args = { .callback = ctrl_tick_cb, .name = "ctrl" };
    ESP_ERROR_CHECK(esp_timer_create(&ctrl_args, &s_ctrl_timer));
    ESP_ERROR_CHECK(esp_timer_start_periodic(s_ctrl_timer, SAMPLE_MS * 1000));
}
