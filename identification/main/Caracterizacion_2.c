/*
 * Caracterizacion.c — Open-loop identification of the spin coater
 *
 *   ESP32 (ESP-IDF v5.x) + DShot600 ESC (RMT) + optical encoder (MCPWM capture)
 *
 * Architecture:
 *   - 1 kHz esp_timer          -> refreshes the DShot frame (the ESC needs continuous frames)
 *   - MCPWM capture (ISR)      -> timestamps every encoder edge with the capture timer (80 MHz)
 *   - esp_timer every SAMPLE_MS -> wakes sample_task (high priority): measures rpm, advances the
 *                                 throttle profile and queues a record. This same skeleton
 *                                 later becomes the PID loop.
 *   - log_task (low priority)  -> prints the records over UART (printf does not affect the timing)
 *
 * Output format (filtered by capture.py):
 *   # comment / metadata
 *   H,k,t_us,seg,thr,rpm,edges        header
 *   D,<k>,<t_us>,<seg>,<thr>,<rpm>,<edges>
 *   END,<drops>
 *
 * Time convention (ZOH, as assumed by iddata in MATLAB):
 *   rpm[k] = speed measured at t[k]     (average over the edges in (t[k-1], t[k]])
 *   thr[k] = throttle applied at t[k]   (held until t[k+1])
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
#define PULSES_REV          30        // slots in the disc

/* ============================ DSHOT ============================= */
#define DSHOT_RES_HZ        40000000
#define DSHOT_BAUD          600000
#define DSHOT_PERIOD_US     1000      // 1 kHz refresh
#define DSHOT_THR_MIN       48        // 48..2047 = throttle; 1..47 are COMMANDS (do not send them!)
#define DSHOT_THR_MAX       2047

/* ========================= MEASUREMENT ========================== */
#define SAMPLE_MS           10        // Ts. Must divide every duration in the profile
#define RPM_MAX_SENSOR      20000     // highest physical rpm you expect to see
// Bounce rejection: edges closer than half a period at RPM_MAX_SENSOR are discarded.
// 60e6 / (20000*30) = 100 us  ->  < 50 us is rejected  (it used to be 200 us, which saturated at 10 000 rpm)
#define MIN_EDGE_US         (60000000UL / ((uint32_t)RPM_MAX_SENSOR * PULSES_REV) / 2)
#define ZERO_TIMEOUT_MS     300       // no edges during this time => rpm = 0 (≈7 rpm minimum)

// Rpm estimator (with an ideal encoder, MT or LAST; REV is for a printed disc that is not ideal):
//   RPM_MT   : new edges in Ts / exact time between them. Delay ≈ Ts/2.
//   RPM_LAST : only the interval between the last 2 edges. Delay ≈ 1 slot period
//              (0.67 ms at 3000 rpm). Exact with an ideal encoder; with a real disc it inherits each slot error.
//   RPM_REV  : time of the last PULSES_REV edges (= 1 exact revolution). Cancels the slot position
//              error and the eccentricity. Delay ≈ T_rev/2 (5 ms at 6000 rpm).
//              If a revolution takes longer than REV_MAX_WIN_MS, it uses fewer edges (limits the delay).
#define RPM_MT              0
#define RPM_LAST            1
#define RPM_REV             2
#ifndef RPM_METHOD
#define RPM_METHOD          RPM_MT
#endif
#define REV_MAX_WIN_MS      50        // with 30 slots: full revolution above 1200 rpm
#define RING_N              32        // power of 2, >= PULSES_REV + 1
_Static_assert(RING_N >= PULSES_REV + 1 && (RING_N & (RING_N - 1)) == 0, "invalid RING_N");

/* ============================ SAFETY ============================ */
#define THR_ABS_MAX         1150      // hard limit (~7000 rpm unloaded at 11.1 V)
#define RPM_ABORT           7500      // if exceeded, ramp to 0 and end of the experiment
#define ABORT_RAMP_MS       2000      // ramp down on abort (avoids regenerating abruptly into the supply)
#define STOP_WAIT_MAX_MS    20000     // max. wait for the motor to stop in "until_stop" segments

/* ========================== EXPERIMENT ========================== */
#define EXP_STATIC    0   // up/down staircase with long dwell -> static curve (+ hysteresis)
#define EXP_STEPS     1   // small ±delta steps around operating points -> K, tau, delay
#define EXP_PRBS      2   // PRBS around an operating point -> tfest/procest
#define EXP_ARRANQUE  3   // the original experiment: steps from 0 with rest periods

#ifndef EXPERIMENT
#define EXPERIMENT    EXP_PRBS      // <-- choose the experiment here
#endif

#define TELEPLOT      0   // 1 = also print >rpm: and >thr: (more serial traffic)

// --- EXP_STATIC ---
#define ST_THR_START  60             // 48 = 0 %; the real start will show in the curve
#define ST_THR_END    1100           // ~6000 rpm under load at 11.1 V (estimate; adjust it)
#define ST_THR_STEP   25             // 42 levels x 2 directions x 4 s ≈ 5.6 min
#define ST_DWELL_MS   4000           // each level; must be >> 4*tau to reach steady state

// --- EXP_STEPS ---
// Above the hysteresis (580) + clean zone (90–440). From highest to lowest.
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
__attribute__((unused)) static const uint16_t ARR_STEPS[] = { 190, 340, 620, 910 };   // large steps: they demand a lot of current
#define ARR_STEP_MS   5000
#define ARR_REST_MS   3000

/* ================================================================ */

static const char *TAG = "IDENT";

/* -------------------- Profile as a list of segments -------------------- */
typedef struct {
    uint16_t thr;
    uint16_t n;            // duration in samples
    bool     until_stop;   // when finished, continue until rpm == 0
} seg_t;

#define MAX_SEG 320   // EXP_STATIC uses ~86, EXP_PRBS ~258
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
    add_seg(0, 1000, false);                       // baseline at rest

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
    uint8_t lfsr = 0x7F;                           // x^7 + x^6 + 1 (maximum length, 127)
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
        add_seg(0, ARR_REST_MS, true);             // rest until it actually stops
        add_seg(ARR_STEPS[i], ARR_STEP_MS, false);
    }
    add_seg(0, 2000, true);
    return "arranque";
#else
#error "invalid EXPERIMENT"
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

// Single write point for the throttle: never lets 1..47 through (DShot commands)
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
static volatile uint32_t s_edge_cnt     = 0;   // accumulated valid edges
static volatile uint32_t s_last_tick    = 0;   // capture timer value at the last valid edge
static volatile uint32_t s_period_tks   = 0;   // interval between the last 2 valid edges
static volatile int64_t  s_last_edge_us = 0;   // same instant in esp_timer time base (only for the timeout)
static volatile uint32_t s_ring[RING_N];       // timestamps of the last RING_N valid edges
static uint32_t s_cap_res_hz   = 0;
static uint32_t s_min_edge_tks = 0;

static bool IRAM_ATTR on_capture(mcpwm_cap_channel_handle_t chan,
                                 const mcpwm_capture_event_data_t *ed, void *ctx)
{
    uint32_t v = ed->cap_value;
    portENTER_CRITICAL_ISR(&s_enc_mux);
    // unsigned subtraction: handles the 32-bit counter overflow (every ~53 s at 80 MHz)
    uint32_t dt = v - s_last_tick;
    if (s_edge_cnt == 0 || dt >= s_min_edge_tks) {
        s_period_tks = (s_edge_cnt == 0) ? 0 : dt;
        s_last_tick = v;
        s_ring[s_edge_cnt & (RING_N - 1)] = v;
        s_edge_cnt++;
        s_last_edge_us = esp_timer_get_time();
    }
    portEXIT_CRITICAL_ISR(&s_enc_mux);
    return false;   // no task is woken from here
}

static void encoder_init(void)
{
    mcpwm_cap_timer_handle_t cap_timer = NULL;
    mcpwm_capture_timer_config_t tcfg = {
        .group_id = 0,
        .clk_src  = MCPWM_CAPTURE_CLK_SRC_DEFAULT,   // 80 MHz APB on ESP32 / ESP32-S3
    };
    ESP_ERROR_CHECK(mcpwm_new_capture_timer(&tcfg, &cap_timer));

    mcpwm_cap_channel_handle_t cap_chan = NULL;
    mcpwm_capture_channel_config_t ccfg = {
        .gpio_num = SENSOR_GPIO,
        .prescale = 1,
        .flags.pos_edge = true,      // same edge as before (POSEDGE)
        .flags.neg_edge = false,
    };
    ESP_ERROR_CHECK(mcpwm_new_capture_channel(cap_timer, &ccfg, &cap_chan));
    // ESP-IDF v6 removed flags.pull_up: the pull-up is configured separately.
    // It is weak (~45 kΩ); an external 4.7–10 kΩ pull-up is better.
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
 * RPM_MT / RPM_LAST estimators.
 * M/T: counts the new edges (M) and divides by the EXACT time
 * between the last edge of this sample and that of the previous one (T, measured by hardware).
 * It does not depend on the real window length or on the ISR latency, and its
 * resolution is not quantized to 60000/(PPR*Ts) rpm as with plain counting.
 */
typedef struct {
    uint32_t prev_cnt;
    uint32_t prev_tick;
    bool     have_ref;
    uint32_t seq0;        // (RPM_REV) first valid edge after the last stop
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
        // the period is valid if the previous edge was not before a stop (have_ref) or if there were >=2 edges now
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
        // No new edges: the current period is at least "since", so
        // rpm <= 60 / (PPR * since). This makes the estimate drop while braking.
        int64_t since = now_us - last_us;
        if (!e->have_ref || since > (int64_t)ZERO_TIMEOUT_MS * 1000) {
            e->rpm = 0.0f;
            e->have_ref = false;      // on restart, do not use an old edge as reference
        } else if (since > 0) {
            float bound = 60.0e6f / ((float)PULSES_REV * (float)since);
            if (e->rpm > bound) e->rpm = bound;
        }
    }
    return e->rpm;
}

/*
 * "Full revolution" estimator: rpm = 60 / T_rev, with T_rev = time of the last
 * PULSES_REV intervals. Since all 30 slots are always included, the position errors of each
 * slot (3D printing) and the disc eccentricity cancel exactly.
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
        e->seq0 = cnt;                 // edges from before the stop are no longer useful
        e->rpm = 0.0f;
        return e->rpm;
    }

    uint32_t avail = cnt - e->seq0;    // edges since the restart
    if (avail < 2) {                   // not even one interval yet
        e->rpm = 0.0f;
        return e->rpm;
    }
    uint32_t n = avail - 1;
    if (n > PULSES_REV) n = PULSES_REV;

    const uint32_t max_win = (uint32_t)((uint64_t)s_cap_res_hz * REV_MAX_WIN_MS / 1000ULL);
    uint32_t t_last = ring[(cnt - 1) & (RING_N - 1)];
    uint32_t dt = t_last - ring[(cnt - 1 - n) & (RING_N - 1)];
    while (n > 1 && dt > max_win) {    // at low speed: fewer edges to bound the delay
        n--;
        dt = t_last - ring[(cnt - 1 - n) & (RING_N - 1)];
    }
    float rpm = (dt > 0) ? (60.0f * (float)n * (float)s_cap_res_hz) / ((float)PULSES_REV * (float)dt) : 0.0f;

    // bound while braking: with no edge for "since", the current period is longer than that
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
    uint8_t  type;     // 0 = data, 1 = end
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

/* ========================= SAMPLING TASK ========================= */
static TaskHandle_t s_sample_task = NULL;
static esp_timer_handle_t s_samp_timer = NULL;

static void sample_tick_cb(void *arg)
{
    // runs in the esp_timer task (not an ISR) -> normal API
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

        // 1) measure
        uint32_t edges;
        float rpm = rpm_update(&est, now, &edges);

        // 2) safety: instead of cutting to 0 (abrupt braking + energy back into the supply),
        //    ramp the throttle down over ABORT_RAMP_MS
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

        // 3) advance the profile (the new throttle is applied at this same instant t[k])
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

        // 4) log (non-blocking)
        rec_t r = {
            .type = 0, .k = k++, .t_us = now - t0,
            .seg = (int16_t)(seg < s_nseg ? seg : s_nseg - 1),
            .thr = thr, .rpm = rpm, .edges = (uint16_t)edges,
        };
        if (xQueueSend(s_logq, &r, 0) != pdTRUE) s_drops++;
    }

    // Stop the timer BEFORE no longer servicing notifications. The task is not deleted:
    // the callback could be using its handle at this very moment.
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

    // ---- Arming ----
    set_throttle(0);
    ESP_LOGI(TAG, "Armando ESC...");
    vTaskDelay(pdMS_TO_TICKS(3000));

    // ---- Logging + sampling ----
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