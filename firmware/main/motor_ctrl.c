/*
 * motor_ctrl.c — Control de velocidad del spin coater
 *
 *   ESC AM32 por DShot600 (RMT, GPIO18) + encoder óptico de 30 huecos (MCPWM capture, GPIO32)
 *
 * Lazo (cada Ts = 10 ms), igual que Control_spin.c / control_03:
 *   programa -> generador de rampa -> ref -> e = ref - rpm
 *   u = thr_ff(ref) + FF_KACC * dref/dt + Kp*e + I        (feedforward estático + de aceleración + PI)
 *   saturación [THR_RUN_MIN, THR_RUN_MAX] + anti-windup por integración condicional
 *
 * PI de MATLAB (pidTuner sobre Gd, Ts = 0.01, ForwardEuler): Kp = 0.3337, Ki = 1.2119
 *
 * Ciclo de un programa:
 *   STOP --INICIAR--> KICK (golpe de arranque) --> RUN: rampa paso 1 -> mantener t1 -> rampa paso 2 ...
 *        --> frenado (rampa a 0 a BRAKE_ACCEL_RPMS, corte bajo RPM_STOP_REF, inercia) --> STOP (standby)
 *
 * Salida por UART durante cada ciclo (compatible con capture.py y plot_control.m):
 *   # comentarios / H,cabecera / D,datos / END,descartes
 */

#include <stdio.h>
#include <string.h>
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
#include "motor_ctrl.h"

/* =========================== HARDWARE =========================== */
#define ESC_GPIO            18
#define SENSOR_GPIO         32
#define PULSES_REV          30        // huecos del disco

// Interruptor de tapa (opcional). -1 = no instalado.
// Conexión sugerida: interruptor entre el GPIO y GND, cerrado con la tapa cerrada (pull-up interno).
#define LID_GPIO            -1
#define LID_OPEN_LEVEL      1         // nivel leído con la tapa ABIERTA

/* ============================ DSHOT ============================= */
#define DSHOT_RES_HZ        40000000
#define DSHOT_BAUD          600000
#define DSHOT_PERIOD_US     1000      // refresco 1 kHz
#define DSHOT_THR_MIN       48        // 48..2047 = throttle; 1..47 son COMANDOS (no se envían nunca)
#define ESC_ARM_MS          3000

/* ===================== CONTROLADOR (MATLAB) ===================== */
#define SAMPLE_MS           10
#define TS_S                (SAMPLE_MS / 1000.0f)
#define PI_KP               0.3337f
#define PI_KI               1.2119f
#define THR_RUN_MIN         50
#define THR_RUN_MAX         720

/* ======================== FEEDFORWARD =========================== */
#define USE_FF              1
#define FF_KACC             0.09f     // throttle extra por rpm/s de rampa (calibrado en control_02_ff)

#if USE_FF
// Curva estática con chuck (rpm -> throttle): static_02 + throttle en régimen de control_01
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
    while (rpm > FF_RPM[i]) i++;
    float f = (rpm - FF_RPM[i - 1]) / (FF_RPM[i] - FF_RPM[i - 1]);
    return FF_THR[i - 1] + f * (FF_THR[i] - FF_THR[i - 1]);
}
#else
static inline float thr_ff(float rpm) { (void)rpm; return 0.0f; }
#endif

/* ======================== FRENADO / PARADA ======================= */
#define BRAKE_ACCEL_RPMS    1000.0f   // rampa de bajada al terminar o al pulsar PARAR
#define RPM_STOP_REF        150.0f    // bajo esto se corta el motor y para por inercia
#define COAST_TIMEOUT_MS    20000     // si no se detiene en este tiempo, se da por parado igual

/* ========================== ARRANQUE ============================ */
#define KICK_THR            160
#define KICK_MIN_MS         150
#define KICK_MAX_MS         1500
#define KICK_EXIT_RPM       250.0f
#define KICK_RETRIES        3
#define STALL_MS            500

/* ========================== MEDICIÓN ============================ */
#define RPM_MAX_SENSOR      20000
#define MIN_EDGE_US         (60000000UL / ((uint32_t)RPM_MAX_SENSOR * PULSES_REV) / 2)   // 50 us
#define ZERO_TIMEOUT_MS     500
#define REV_MAX_WIN_MS      50
#define RING_N              32
_Static_assert(RING_N >= PULSES_REV + 1 && (RING_N & (RING_N - 1)) == 0, "RING_N inválido");
#define MEDIAN3_FILTER      1

/* ========================== SEGURIDAD =========================== */
#define RPM_ABORT           5000.0f
#define ABORT_RAMP_MS       2000

/* ================================================================ */
static const char *TAG = "MOTOR";

static inline float clampf(float x, float lo, float hi) { return x < lo ? lo : (x > hi ? hi : x); }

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
static volatile uint32_t s_last_period  = 0;   // último periodo válido entre flancos [ticks]
static volatile int64_t  s_last_edge_us = 0;
static volatile uint32_t s_ring[RING_N];
static uint32_t s_cap_res_hz   = 0;
static uint32_t s_min_edge_tks = 0;

static bool IRAM_ATTR on_capture(mcpwm_cap_channel_handle_t chan,
                                 const mcpwm_capture_event_data_t *ed, void *ctx)
{
    uint32_t v = ed->cap_value;
    portENTER_CRITICAL_ISR(&s_enc_mux);
    uint32_t dt = v - s_last_tick;
    // Rechaza un flanco que llega antes de la mitad del periodo anterior (flanco falso).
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
    ESP_ERROR_CHECK(gpio_set_pull_mode(SENSOR_GPIO, GPIO_PULLUP_ONLY));

    mcpwm_capture_event_callbacks_t cbs = { .on_cap = on_capture };
    ESP_ERROR_CHECK(mcpwm_capture_channel_register_event_callbacks(cap_chan, &cbs, NULL));
    ESP_ERROR_CHECK(mcpwm_capture_channel_enable(cap_chan));
    ESP_ERROR_CHECK(mcpwm_capture_timer_enable(cap_timer));
    ESP_ERROR_CHECK(mcpwm_capture_timer_start(cap_timer));
    ESP_ERROR_CHECK(mcpwm_capture_timer_get_resolution(cap_timer, &s_cap_res_hz));
    s_min_edge_tks = (uint32_t)((uint64_t)s_cap_res_hz * MIN_EDGE_US / 1000000ULL);
}

/* =================== ESTIMADOR DE RPM (una vuelta) ================ */
typedef struct {
    uint32_t seq0;
    float    rpm;
} rpm_est_t;

static float rpm_measure(rpm_est_t *e, int64_t now_us)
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

static float median3(float a, float b, float c)
{
    if (a > b) { float t = a; a = b; b = t; }
    if (b > c) { b = c; }
    return (a > b) ? a : b;
}

/* ======================== TAPA (opcional) ======================== */
static void lid_init(void)
{
#if LID_GPIO >= 0
    gpio_config_t io = {
        .pin_bit_mask = 1ULL << LID_GPIO,
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
    };
    ESP_ERROR_CHECK(gpio_config(&io));
#endif
}

bool motor_lid_open(void)
{
#if LID_GPIO >= 0
    return gpio_get_level(LID_GPIO) == LID_OPEN_LEVEL;
#else
    return false;
#endif
}

/* ============================ LOGGING ============================ */
typedef struct {
    uint8_t  type;     // 0 = dato, 1 = fin de ciclo, 2 = inicio de ciclo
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
static program_t s_run_prog;          // copia del programa en curso (para imprimir la cabecera)

static void log_task(void *arg)
{
    rec_t r;
    while (1) {
        if (xQueueReceive(s_logq, &r, portMAX_DELAY) != pdTRUE) continue;
        if (r.type == 2) {
            printf("# ctrl Ts_ms=%d Kp=%.4f Ki=%.4f thr=[%d,%d] ff=%d kacc=%.3f\n",
                   SAMPLE_MS, PI_KP, PI_KI, THR_RUN_MIN, THR_RUN_MAX, USE_FF, FF_KACC);
            printf("# Programa: %d pasos\n", s_run_prog.n_steps);
            for (int i = 0; i < s_run_prog.n_steps; i++) {
                printf("#  paso %d: %u rpm, %u rpm/s, %u s\n", i, s_run_prog.step[i].rpm,
                       s_run_prog.step[i].accel, s_run_prog.step[i].time_s);
            }
            printf("H,k,t_us,step,mode,target,ref,rpm,rpm_raw,thr,integ\n");
            s_drops = 0;
            continue;
        }
        if (r.type == 1) { printf("END,%lu\n", (unsigned long)s_drops); fflush(stdout); continue; }
        printf("D,%lu,%lld,%d,%u,%.1f,%.1f,%.1f,%.1f,%u,%.1f\n",
               (unsigned long)r.k, (long long)r.t_us, r.step, r.mode,
               r.target, r.ref, r.rpm, r.rpm_raw, r.thr, r.integ);
    }
}

static void log_send(const rec_t *r)
{
    if (xQueueSend(s_logq, r, 0) != pdTRUE) s_drops++;
}

/* ================== INTERFAZ CON EL RESTO DEL PROGRAMA ============ */
static portMUX_TYPE s_st_mux = portMUX_INITIALIZER_UNLOCKED;
static motor_status_t s_status = { .phase = PH_IDLE };
static program_t s_pending;
static bool s_cmd_start = false, s_cmd_stop = false, s_cmd_clear = false;

static uint16_t clamp_u16(uint16_t v, uint16_t lo, uint16_t hi) { return v < lo ? lo : (v > hi ? hi : v); }

bool motor_start(const program_t *p)
{
    if (p == NULL || p->n_steps < 1 || p->n_steps > PROG_MAX_STEPS) return false;
    if (motor_lid_open()) return false;

    program_t q = *p;
    for (int i = 0; i < q.n_steps; i++) {
        q.step[i].rpm    = clamp_u16(q.step[i].rpm,    RPM_SET_MIN,  RPM_SET_MAX);
        q.step[i].accel  = clamp_u16(q.step[i].accel,  ACC_SET_MIN,  ACC_SET_MAX);
        q.step[i].time_s = clamp_u16(q.step[i].time_s, TIME_SET_MIN, TIME_SET_MAX);
    }

    bool ok = false;
    portENTER_CRITICAL(&s_st_mux);
    if (s_status.phase == PH_IDLE && s_status.rpm == 0.0f && !s_cmd_start) {
        s_pending = q;
        s_cmd_start = true;
        s_status.phase = PH_START;      // visible de inmediato para la interfaz
        ok = true;
    }
    portEXIT_CRITICAL(&s_st_mux);
    return ok;
}

void motor_stop(void)
{
    portENTER_CRITICAL(&s_st_mux);
    s_cmd_stop = true;
    portEXIT_CRITICAL(&s_st_mux);
}

void motor_clear_fault(void)
{
    portENTER_CRITICAL(&s_st_mux);
    s_cmd_clear = true;
    portEXIT_CRITICAL(&s_st_mux);
}

void motor_get_status(motor_status_t *s)
{
    portENTER_CRITICAL(&s_st_mux);
    *s = s_status;
    portEXIT_CRITICAL(&s_st_mux);
}

uint32_t program_estimate_s(const program_t *p)
{
    float t = 0.3f, prev = 0.0f;   // 0.3 s: golpe de arranque
    for (int i = 0; i < p->n_steps; i++) {
        float acc = p->step[i].accel > 0 ? p->step[i].accel : ACC_SET_MIN;
        t += fabsf((float)p->step[i].rpm - prev) / acc + p->step[i].time_s;
        prev = p->step[i].rpm;
    }
    t += prev / BRAKE_ACCEL_RPMS + 2.0f;   // frenado + parada por inercia (aprox.)
    return (uint32_t)lroundf(t);
}

/* ======================= LAZO DE CONTROL ========================= */
typedef enum { M_STOP = 0, M_KICK, M_RUN, M_FAULT } ctrl_mode_t;   // mismos códigos que el log anterior

static TaskHandle_t       s_ctrl_task  = NULL;
static esp_timer_handle_t s_ctrl_timer = NULL;

static void ctrl_tick_cb(void *arg) { xTaskNotifyGive(s_ctrl_task); }

static void ctrl_task(void *arg)
{
    rpm_est_t est = { 0 };
    float y_hist[3] = { 0 };

    ctrl_mode_t mode = M_STOP;
    motor_fault_t fault = FLT_NONE;
    program_t prog = { 0 };
    bool running = false;     // hay un ciclo en curso (desde INICIAR hasta que el motor se detiene)
    bool braking = false;     // fase de frenado final
    bool reached = false;     // la rampa llegó al objetivo del paso
    bool aborted = false;
    bool clear_pending = false;   // el usuario borró el error; se aplica cuando el motor se detiene
    int  step = 0;
    float target = 0.0f, accel = BRAKE_ACCEL_RPMS, ref = 0.0f, I = 0.0f;
    uint16_t thr = 0, thr_at_fault = 0;
    uint32_t hold_k = 0, kick_k = 0, stall_k = 0, abort_k = 0, coast_k = 0, k = 0;
    int kick_tries = 0;
    int64_t t_run0 = 0;
    const uint32_t ramp_down_k = ABORT_RAMP_MS / SAMPLE_MS;

#define ENTER_FAULT(code) do { mode = M_FAULT; fault = (code); thr_at_fault = thr; abort_k = 0; \
                               braking = false; reached = false; clear_pending = false; } while (0)
#define BEGIN_BRAKE()     do { braking = true; reached = false; target = 0.0f; \
                               accel = BRAKE_ACCEL_RPMS; } while (0)
#define END_RUN()         do { running = false; braking = false; \
                               rec_t e_ = { .type = 1 }; log_send(&e_); } while (0)

    while (1) {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        int64_t now = esp_timer_get_time();

        /* ---- 1) Medición ---- */
        float y_raw = rpm_measure(&est, now);
        y_hist[2] = y_hist[1];  y_hist[1] = y_hist[0];  y_hist[0] = y_raw;
        float y = MEDIAN3_FILTER ? median3(y_hist[0], y_hist[1], y_hist[2]) : y_raw;
        if (y_raw == 0.0f) y = 0.0f;

        /* ---- 2) Órdenes de la interfaz ---- */
        bool c_start = false, c_stop, c_clear;
        portENTER_CRITICAL(&s_st_mux);
        if (s_cmd_start) { c_start = true; prog = s_pending; s_cmd_start = false; }
        c_stop  = s_cmd_stop;   s_cmd_stop  = false;
        c_clear = s_cmd_clear;  s_cmd_clear = false;
        portEXIT_CRITICAL(&s_st_mux);

        if (c_start && !running && mode == M_STOP && fault == FLT_NONE) {
            running = true;  braking = false;  reached = false;  aborted = false;
            step = 0;  target = prog.step[0].rpm;  accel = prog.step[0].accel;  hold_k = 0;
            mode = M_KICK;  kick_k = 0;  kick_tries = 0;
            t_run0 = now;  k = 0;
            s_run_prog = prog;
            rec_t s = { .type = 2 };
            log_send(&s);
        }
        if (c_stop && running && !braking && mode != M_FAULT) {
            aborted = true;
            BEGIN_BRAKE();
            if (mode == M_KICK) { thr = set_throttle(0); mode = M_STOP; coast_k = 0; }
        }
        if (c_clear && mode == M_FAULT) clear_pending = true;
        if (clear_pending && mode == M_FAULT && !running) {
            fault = FLT_NONE;  mode = M_STOP;  clear_pending = false;
        }

        /* ---- 3) Seguridad ---- */
        if (mode != M_FAULT && y > RPM_ABORT) {
            ENTER_FAULT(FLT_OVERSPEED);
        } else if (mode != M_FAULT && running && motor_lid_open()) {
            ENTER_FAULT(FLT_LID);
        }

        /* ---- 4) Avance del programa: tiempo a velocidad constante ---- */
        if (running && !braking && mode == M_RUN && reached) {
            hold_k++;
            if (hold_k * SAMPLE_MS >= (uint32_t)prog.step[step].time_s * 1000u) {
                if (step + 1 < prog.n_steps) {
                    step++;
                    target = prog.step[step].rpm;  accel = prog.step[step].accel;
                    reached = false;  hold_k = 0;
                } else {
                    BEGIN_BRAKE();
                }
            }
        }

        /* ---- 5) Máquina de estados + PI ---- */
        switch (mode) {
        case M_STOP:
            thr = set_throttle(0);
            I = 0.0f;  ref = 0.0f;
            if (running) {                       // parada por inercia tras el frenado
                coast_k++;
                if (y == 0.0f || coast_k * SAMPLE_MS >= COAST_TIMEOUT_MS) END_RUN();
            }
            break;

        case M_KICK:
            thr = set_throttle(KICK_THR);
            kick_k++;
            if (kick_k * SAMPLE_MS >= KICK_MIN_MS && y >= KICK_EXIT_RPM) {
                // Transferencia sin salto: rampa desde la rpm medida, integrador = lo que falta al feedforward
                ref = y;
                I = 0.0f;
                mode = M_RUN;  stall_k = 0;
            } else if (kick_k * SAMPLE_MS >= KICK_MAX_MS) {
                if (++kick_tries >= KICK_RETRIES) {
                    ENTER_FAULT(FLT_NO_START);
                } else {
                    kick_k = 0;
                }
            }
            break;

        case M_RUN: {
            // Generador de rampa
            float dr = clampf(target - ref, -accel * TS_S, accel * TS_S);
            ref += dr;
            if (!braking && !reached && fabsf(target - ref) < 1e-3f) { ref = target; reached = true; hold_k = 0; }

            // Frenado: bajo RPM_STOP_REF se corta y el motor para por inercia
            if (braking && ref <= RPM_STOP_REF) {
                thr = set_throttle(0);  I = 0.0f;
                mode = M_STOP;  coast_k = 0;
                break;
            }

            // PI + feedforward estático + feedforward de aceleración, con anti-windup
            float e = ref - y;
            float u = thr_ff(ref) + (USE_FF ? FF_KACC * (dr / TS_S) : 0.0f) + PI_KP * e + I;
            float u_sat = clampf(u, (float)THR_RUN_MIN, (float)THR_RUN_MAX);
            bool sat_hi = (u > THR_RUN_MAX) && (e > 0.0f);
            bool sat_lo = (u < THR_RUN_MIN) && (e < 0.0f);
            if (!sat_hi && !sat_lo) I += PI_KI * TS_S * e;
            thr = set_throttle((int)lroundf(u_sat));

            // Motor detenido estando en RUN
            if (y == 0.0f && ref > 0.0f) {
                if (++stall_k * SAMPLE_MS >= STALL_MS) {
                    if (braking) { thr = set_throttle(0); I = 0.0f; mode = M_STOP; coast_k = 0; }
                    else         { mode = M_KICK; kick_k = 0; kick_tries = 0; }
                }
            } else {
                stall_k = 0;
            }
            break;
        }

        case M_FAULT:
        default:
            // Throttle a 0 en rampa (sin frenazo), luego queda esperando que el usuario borre el error
            if (abort_k < ramp_down_k) {
                abort_k++;
                int v = (int)(thr_at_fault * (1.0f - (float)abort_k / ramp_down_k));
                thr = set_throttle(v < DSHOT_THR_MIN ? 0 : v);
            } else {
                thr = set_throttle(0);
            }
            I = 0.0f;  ref = 0.0f;
            if (running && abort_k >= ramp_down_k && y == 0.0f) END_RUN();
            if (running && abort_k >= ramp_down_k + COAST_TIMEOUT_MS / SAMPLE_MS) END_RUN();
            if (running && abort_k >= ramp_down_k) abort_k++;   // cuenta el tiempo de inercia
            break;
        }

        /* ---- 6) Publicar estado ---- */
        motor_status_t st = {
            .fault = fault, .aborted = aborted,
            .step = (uint8_t)step, .n_steps = prog.n_steps,
            .target = target, .ref = ref, .rpm = y, .thr = thr,
            .hold_ms = reached ? hold_k * SAMPLE_MS : 0,
            .hold_total_ms = (prog.n_steps ? (uint32_t)prog.step[step].time_s * 1000u : 0),
            .run_ms = running ? (uint32_t)((now - t_run0) / 1000) : s_status.run_ms,
        };
        if (mode == M_FAULT)       st.phase = PH_FAULT;
        else if (!running)         st.phase = PH_IDLE;
        else if (braking)          st.phase = PH_BRAKE;
        else if (mode == M_KICK)   st.phase = PH_START;
        else if (reached)          st.phase = PH_HOLD;
        else                       st.phase = PH_RAMP;

        portENTER_CRITICAL(&s_st_mux);
        if (s_cmd_start) st.phase = PH_START;   // orden recibida pero aún no procesada
        s_status = st;
        portEXIT_CRITICAL(&s_st_mux);

        /* ---- 7) Registro del ciclo ---- */
        if (running) {
            rec_t r = {
                .type = 0, .k = k++, .t_us = now - t_run0, .step = (int8_t)step,
                .mode = (uint8_t)mode, .target = target, .ref = ref, .rpm = y, .rpm_raw = y_raw,
                .thr = thr, .integ = I,
            };
            log_send(&r);
        }
    }
}

/* ============================== INIT ============================= */
void motor_init(void)
{
    encoder_init();
    lid_init();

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
    vTaskDelay(pdMS_TO_TICKS(ESC_ARM_MS));

    s_logq = xQueueCreate(256, sizeof(rec_t));
    xTaskCreatePinnedToCore(log_task, "log", 4096, NULL, 3, NULL, 0);

    // Control en el núcleo 1, prioridad alta; la pantalla y el log van en el núcleo 0
    xTaskCreatePinnedToCore(ctrl_task, "ctrl", 4096, NULL, configMAX_PRIORITIES - 2, &s_ctrl_task, 1);

    const esp_timer_create_args_t ctrl_args = { .callback = ctrl_tick_cb, .name = "ctrl" };
    ESP_ERROR_CHECK(esp_timer_create(&ctrl_args, &s_ctrl_timer));
    ESP_ERROR_CHECK(esp_timer_start_periodic(s_ctrl_timer, SAMPLE_MS * 1000));
}
