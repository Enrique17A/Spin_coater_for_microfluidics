/*
 * spin_coater.c — Interfaz del spin coater: OLED SH1107 + perilla con botón + programas guardados
 *
 * Uso:
 *   - Girar la perilla: moverse por el menú.  Pulsar: editar el valor (girar cambia, pulsar confirma,
 *     mantener pulsado cancela).
 *   - Programa P1..P3 (se guardan en flash), cada uno con 1..5 pasos: rpm, aceleración y tiempo.
 *   - INICIAR -> pantalla de confirmación (NO / SI) -> el motor arranca, sube en rampa, mantiene el
 *     tiempo de cada paso, frena y queda en standby.
 *   - Durante el giro, pulsar la perilla = PARAR (frena y se detiene).
 *
 * El control de velocidad está en motor_ctrl.c; aquí solo se le pasan programas y se lee su estado.
 */
#include <stdio.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "nvs_flash.h"
#include "nvs.h"
#include "driver/gpio.h"
#include "motor_ctrl.h"
#include "display.h"
#include "knob.h"

/* ============================ OPCIONES ============================ */
#define BUZZER_GPIO         23        // zumbador activo (opcional). -1 = no instalado
#define UI_PERIOD_MS        20
#define REFRESH_RUN_MS      200       // refresco de la pantalla durante el giro
#define REFRESH_IDLE_MS     500
#define N_PROGS             3

static const char *TAG = "UI";

/* ============================ PROGRAMAS =========================== */
static program_t s_progs[N_PROGS];
static int s_cur = 0;          // programa seleccionado
static int s_edit_step = 0;    // paso que se está editando

static const program_t DEFAULT_PROGS[N_PROGS] = {
    { .n_steps = 1, .step = { { 1000, 500, 30 } } },
    { .n_steps = 2, .step = { { 500, 300, 10 }, { 3000, 1000, 30 } } },
    { .n_steps = 1, .step = { { 2000, 1000, 60 } } },
};

static bool program_valid(const program_t *p)
{
    if (p->n_steps < 1 || p->n_steps > PROG_MAX_STEPS) return false;
    for (int i = 0; i < p->n_steps; i++) {
        const prog_step_t *s = &p->step[i];
        if (s->rpm < RPM_SET_MIN || s->rpm > RPM_SET_MAX) return false;
        if (s->accel < ACC_SET_MIN || s->accel > ACC_SET_MAX) return false;
        if (s->time_s < TIME_SET_MIN || s->time_s > TIME_SET_MAX) return false;
    }
    return true;
}

static void progs_load(void)
{
    memcpy(s_progs, DEFAULT_PROGS, sizeof(s_progs));
    nvs_handle_t h;
    if (nvs_open("spin", NVS_READONLY, &h) != ESP_OK) return;
    for (int i = 0; i < N_PROGS; i++) {
        char key[8];
        snprintf(key, sizeof(key), "prog%d", i);
        program_t p;
        size_t sz = sizeof(p);
        if (nvs_get_blob(h, key, &p, &sz) == ESP_OK && sz == sizeof(p) && program_valid(&p)) s_progs[i] = p;
    }
    uint8_t c = 0;
    if (nvs_get_u8(h, "cur", &c) == ESP_OK && c < N_PROGS) s_cur = c;
    nvs_close(h);
}

static void prog_save(int i)
{
    nvs_handle_t h;
    if (nvs_open("spin", NVS_READWRITE, &h) != ESP_OK) return;
    char key[8];
    snprintf(key, sizeof(key), "prog%d", i);
    nvs_set_blob(h, key, &s_progs[i], sizeof(program_t));
    nvs_set_u8(h, "cur", (uint8_t)s_cur);
    nvs_commit(h);
    nvs_close(h);
}

/* ============================ ZUMBADOR ============================ */
#if BUZZER_GPIO >= 0
static int s_beep_left = 0;        // medios ciclos que faltan
static int64_t s_beep_t = 0;
#endif

static void beep(int n)
{
#if BUZZER_GPIO >= 0
    s_beep_left = 2 * n;
    s_beep_t = 0;
#else
    (void)n;
#endif
}

static void beep_update(int64_t now)
{
#if BUZZER_GPIO >= 0
    if (s_beep_left > 0 && now - s_beep_t >= 150000) {
        s_beep_t = now;
        s_beep_left--;
        gpio_set_level(BUZZER_GPIO, s_beep_left & 1);
    }
#else
    (void)now;
#endif
}

/* =========================== INTERFAZ ============================= */
typedef enum { IT_PROG = 0, IT_NSTEPS, IT_STEP, IT_RPM, IT_ACC, IT_TIME, IT_START, IT_COUNT } item_t;
typedef enum { UI_MENU, UI_EDIT, UI_CONFIRM, UI_RUN, UI_RESULT, UI_FAULT } ui_state_t;

static ui_state_t s_ui = UI_MENU;
static int  s_sel = IT_RPM;            // ítem seleccionado en el menú
static int  s_confirm_yes = 0;         // 0 = NO, 1 = SI
static program_t s_backup;             // para cancelar una edición
static int  s_backup_cur, s_backup_step;
static motor_status_t s_last;          // último estado leído
static uint32_t s_result_ms = 0;
static bool s_result_aborted = false;
static motor_fault_t s_result_fault = FLT_NONE;
static char s_msg[24] = "";
static int64_t s_msg_until = 0;

static void show_msg(const char *m, int64_t now)
{
    snprintf(s_msg, sizeof(s_msg), "%s", m);
    s_msg_until = now + 2000000;
}

static void fmt_time(char *buf, size_t n, uint32_t s)
{
    snprintf(buf, n, "%lu:%02lu", (unsigned long)(s / 60), (unsigned long)(s % 60));
}

static int clampi(int v, int lo, int hi) { return v < lo ? lo : (v > hi ? hi : v); }

static void edit_apply(int d, bool fast)
{
    program_t *p = &s_progs[s_cur];
    prog_step_t *st = &p->step[s_edit_step];
    switch (s_sel) {
    case IT_PROG:
        s_cur = clampi(s_cur + d, 0, N_PROGS - 1);
        s_edit_step = 0;
        break;
    case IT_NSTEPS: {
        int old = p->n_steps;
        int n = clampi(old + d, 1, PROG_MAX_STEPS);
        for (int i = old; i < n; i++) p->step[i] = p->step[i - 1];   // pasos nuevos = copia del anterior
        p->n_steps = (uint8_t)n;
        if (s_edit_step >= n) s_edit_step = n - 1;
        break;
    }
    case IT_STEP:
        s_edit_step = clampi(s_edit_step + d, 0, p->n_steps - 1);
        break;
    case IT_RPM:
        st->rpm = (uint16_t)clampi(st->rpm + d * (fast ? 100 : 10), RPM_SET_MIN, RPM_SET_MAX);
        break;
    case IT_ACC:
        st->accel = (uint16_t)clampi(st->accel + d * (fast ? 200 : 50), ACC_SET_MIN, ACC_SET_MAX);
        break;
    case IT_TIME: {
        int base = st->time_s < 60 ? 1 : 5;
        st->time_s = (uint16_t)clampi(st->time_s + d * base * (fast ? 10 : 1), TIME_SET_MIN, TIME_SET_MAX);
        break;
    }
    default:
        break;
    }
}

/* --------------------------- Pantallas --------------------------- */
static void draw_header(const char *left, const char *right)
{
    display_fill_rect(0, 0, DISP_W, 11, true);
    display_text(2, 2, left, 1, true);
    if (right) display_text_right(126, 2, right, 1, true);
}

static void draw_menu(void)
{
    const program_t *p = &s_progs[s_cur];
    const prog_step_t *st = &p->step[s_edit_step];
    char buf[48], hdr[16];

    snprintf(hdr, sizeof(hdr), "P%d", s_cur + 1);
    draw_header("SPIN COATER", hdr);

    for (int i = 0; i < IT_COUNT; i++) {
        int y = 15 + i * 12;
        bool sel = (i == s_sel);
        bool editing = sel && s_ui == UI_EDIT;
        const char *label = "";
        buf[0] = 0;
        switch (i) {
        case IT_PROG:   label = "Programa";     snprintf(buf, sizeof(buf), "P%d", s_cur + 1); break;
        case IT_NSTEPS: label = "Pasos";        snprintf(buf, sizeof(buf), "%d", p->n_steps); break;
        case IT_STEP:   label = "Editar paso";  snprintf(buf, sizeof(buf), "%d/%d", s_edit_step + 1, p->n_steps); break;
        case IT_RPM:    label = " RPM";         snprintf(buf, sizeof(buf), "%u", st->rpm); break;
        case IT_ACC:    label = " Acel";        snprintf(buf, sizeof(buf), "%u rpm/s", st->accel); break;
        case IT_TIME:   label = " Tiempo";      fmt_time(buf, sizeof(buf), st->time_s); break;
        case IT_START:  label = "INICIAR";      break;
        }
        if (i == IT_START) {
            if (sel) display_fill_rect(0, y - 2, DISP_W, 11, true);
            display_text_center(y, ">> INICIAR <<", 1, sel);
            continue;
        }
        if (sel && !editing) display_text(0, y, ">", 1, false);
        display_text(8, y, label, 1, false);
        if (editing) {
            int w = display_text_width(buf, 1);
            display_fill_rect(126 - w - 2, y - 2, w + 4, 11, true);
        }
        display_text_right(126, y, buf, 1, editing);
    }

    display_hline(0, 100, DISP_W, true);
    char t[16];
    fmt_time(t, sizeof(t), program_estimate_s(p));
    snprintf(buf, sizeof(buf), "Total aprox %s", t);
    display_text(2, 104, buf, 1, false);
    if (motor_lid_open())
        display_text_center(117, "TAPA ABIERTA", 1, false);
    else
        display_text_center(117, s_ui == UI_EDIT ? "OK:pulsa Cancel:mant" : "Pulsa para editar", 1, false);
}

static void draw_confirm(void)
{
    const program_t *p = &s_progs[s_cur];
    char buf[40], t[16];
    display_text_center(2, "INICIAR?", 2, false);
    snprintf(buf, sizeof(buf), "P%d  %d paso%s", s_cur + 1, p->n_steps, p->n_steps > 1 ? "s" : "");
    display_text_center(22, buf, 1, false);
    for (int i = 0; i < p->n_steps; i++) {
        fmt_time(t, sizeof(t), p->step[i].time_s);
        snprintf(buf, sizeof(buf), "%d: %4u rpm  %s", i + 1, p->step[i].rpm, t);
        display_text(4, 34 + i * 10, buf, 1, false);
    }
    fmt_time(t, sizeof(t), program_estimate_s(p));
    snprintf(buf, sizeof(buf), "Total aprox %s", t);
    display_text_center(88, buf, 1, false);

    // Opciones NO / SI
    const int y = 104, w = 44, h = 20;
    for (int i = 0; i < 2; i++) {
        int x = i == 0 ? 10 : 74;
        bool on = (i == s_confirm_yes);
        if (on) display_fill_rect(x, y, w, h, true); else display_rect(x, y, w, h, true);
        const char *s = i == 0 ? "NO" : "SI";
        display_text(x + (w - display_text_width(s, 2)) / 2, y + 3, s, 2, on);
    }
}

static const char *phase_name(motor_phase_t ph)
{
    switch (ph) {
    case PH_START: return "ARRANQUE";
    case PH_RAMP:  return "RAMPA";
    case PH_HOLD:  return "ESTABLE";
    case PH_BRAKE: return "FRENANDO";
    case PH_FAULT: return "ERROR";
    default:       return "STANDBY";
    }
}

static void draw_run(const motor_status_t *s)
{
    char buf[48], a[16], b[16];
    snprintf(buf, sizeof(buf), "P%d %d/%d", s_cur + 1, s->step + 1, s->n_steps);
    draw_header(phase_name(s->phase), buf);

    display_text(2, 15, "Setpoint", 1, false);
    snprintf(buf, sizeof(buf), "%.0f rpm", s->phase == PH_BRAKE ? 0.0f : s->target);
    display_text_right(126, 15, buf, 1, false);

    display_text(2, 27, "Medida", 1, false);
    snprintf(buf, sizeof(buf), "%.0f", s->rpm);
    display_text_center(37, buf, 3, false);
    display_text_right(126, 52, "rpm", 1, false);

    display_text(2, 64, "Throttle", 1, false);
    snprintf(buf, sizeof(buf), "%u", s->thr);
    display_text_right(126, 64, buf, 1, false);

    display_text(2, 76, "Paso", 1, false);
    if (s->phase == PH_HOLD) {
        fmt_time(a, sizeof(a), s->hold_ms / 1000);
        fmt_time(b, sizeof(b), s->hold_total_ms / 1000);
        snprintf(buf, sizeof(buf), "%s / %s", a, b);
    } else {
        snprintf(buf, sizeof(buf), "%s", s->phase == PH_RAMP ? "rampa..." : s->phase == PH_START ? "arranque..." : "fin");
    }
    display_text_right(126, 76, buf, 1, false);

    // Barra de progreso del tiempo del paso
    display_rect(0, 88, DISP_W, 8, true);
    if (s->hold_total_ms > 0) {
        uint32_t f = s->phase == PH_BRAKE ? 126 : (uint32_t)(126ULL * s->hold_ms / s->hold_total_ms);
        display_fill_rect(1, 89, (int)(f > 126 ? 126 : f), 6, true);
    }

    fmt_time(a, sizeof(a), s->run_ms / 1000);
    fmt_time(b, sizeof(b), program_estimate_s(&s_progs[s_cur]));
    snprintf(buf, sizeof(buf), "Total %s / ~%s", a, b);
    display_text(2, 100, buf, 1, false);

    display_fill_rect(0, 114, DISP_W, 14, true);
    display_text_center(117, s->phase == PH_BRAKE ? "DETENIENDO..." : "PULSA = PARAR", 1, true);
}

static void draw_result(void)
{
    char buf[40], t[16];
    display_text_center(14, s_result_aborted ? "DETENIDO" : "TERMINADO", 2, false);
    fmt_time(t, sizeof(t), s_result_ms / 1000);
    snprintf(buf, sizeof(buf), "Tiempo total %s", t);
    display_text_center(48, buf, 1, false);
    snprintf(buf, sizeof(buf), "Programa P%d", s_cur + 1);
    display_text_center(62, buf, 1, false);
    display_text_center(117, "Pulsa para volver", 1, false);
}

static void draw_fault(const motor_status_t *s)
{
    char buf[40];
    display_text_center(10, "ERROR", 2, false);
    const char *l1 = "", *l2 = "";
    switch (s_result_fault) {
    case FLT_NO_START:  l1 = "El motor no arranco";  l2 = "Revisa ESC/chuck";     break;
    case FLT_OVERSPEED: l1 = "Velocidad imposible";  l2 = "Revisa el sensor";     break;
    case FLT_LID:       l1 = "Tapa abierta";         l2 = "durante el giro";      break;
    default:            l1 = "Desconocido";          break;
    }
    display_text_center(40, l1, 1, false);
    display_text_center(52, l2, 1, false);
    snprintf(buf, sizeof(buf), "rpm %.0f", s->rpm);
    display_text_center(74, buf, 1, false);
    display_text_center(117, s->rpm > 0 ? "Espera a que pare" : "Pulsa para volver", 1, false);
}

static void draw_msg_overlay(void)
{
    int w = display_text_width(s_msg, 1) + 10;
    int x = (DISP_W - w) / 2;
    display_fill_rect(x, 52, w, 20, false);
    display_rect(x, 52, w, 20, true);
    display_text_center(58, s_msg, 1, false);
}

/* --------------------------- Lógica ------------------------------ */
static void ui_task(void *arg)
{
    int64_t last_draw = 0;
    bool dirty = true;

    while (1) {
        vTaskDelay(pdMS_TO_TICKS(UI_PERIOD_MS));
        int64_t now = esp_timer_get_time();
        bool fast = false;
        int d = knob_get_steps(&fast);
        btn_event_t btn = knob_get_button();
        motor_get_status(&s_last);
        beep_update(now);
        if (d != 0 || btn != BTN_NONE) dirty = true;

        switch (s_ui) {
        case UI_MENU:
            if (d) s_sel = clampi(s_sel + d, 0, IT_COUNT - 1);
            if (btn == BTN_SHORT) {
                if (s_sel == IT_START) {
                    if (motor_lid_open()) show_msg("Cierra la tapa", now);
                    else { s_ui = UI_CONFIRM; s_confirm_yes = 0; }
                } else {
                    s_backup = s_progs[s_cur];
                    s_backup_cur = s_cur;
                    s_backup_step = s_edit_step;
                    s_ui = UI_EDIT;
                }
            }
            break;

        case UI_EDIT:
            if (d) edit_apply(d, fast);
            if (btn == BTN_SHORT) {                 // confirmar
                if (s_sel != IT_STEP) prog_save(s_cur);
                s_ui = UI_MENU;
            } else if (btn == BTN_LONG) {           // cancelar
                s_cur = s_backup_cur;
                s_progs[s_cur] = s_backup;
                s_edit_step = s_backup_step;
                s_ui = UI_MENU;
            }
            break;

        case UI_CONFIRM:
            if (d) s_confirm_yes = d > 0 ? 1 : 0;
            if (btn == BTN_LONG) s_ui = UI_MENU;
            if (btn == BTN_SHORT) {
                if (!s_confirm_yes) {
                    s_ui = UI_MENU;
                } else if (motor_start(&s_progs[s_cur])) {
                    prog_save(s_cur);
                    s_ui = UI_RUN;
                } else {
                    show_msg(motor_lid_open() ? "Cierra la tapa" : "Motor ocupado", now);
                    s_ui = UI_MENU;
                }
            }
            break;

        case UI_RUN:
            if (btn != BTN_NONE) motor_stop();
            if (s_last.phase == PH_FAULT) {
                s_result_fault = s_last.fault;
                s_ui = UI_FAULT;
                beep(5);
                dirty = true;
            } else if (s_last.phase == PH_IDLE) {
                s_result_ms = s_last.run_ms;
                s_result_aborted = s_last.aborted;
                s_ui = UI_RESULT;
                beep(s_last.aborted ? 1 : 3);
                dirty = true;
            }
            break;

        case UI_RESULT:
            if (btn == BTN_SHORT) s_ui = UI_MENU;
            break;

        case UI_FAULT:
            if (btn == BTN_SHORT) motor_clear_fault();
            if (s_last.phase == PH_IDLE) { s_ui = UI_MENU; dirty = true; }
            break;
        }

        /* ---- Dibujo (en esta tarea, nunca en el lazo de control) ---- */
        bool has_msg = now < s_msg_until;
        int period = (s_ui == UI_RUN || s_ui == UI_FAULT) ? REFRESH_RUN_MS : REFRESH_IDLE_MS;
        if (dirty || now - last_draw >= (int64_t)period * 1000) {
            display_clear();
            switch (s_ui) {
            case UI_MENU:
            case UI_EDIT:    draw_menu();             break;
            case UI_CONFIRM: draw_confirm();          break;
            case UI_RUN:     draw_run(&s_last);       break;
            case UI_RESULT:  draw_result();           break;
            case UI_FAULT:   draw_fault(&s_last);     break;
            }
            if (has_msg) draw_msg_overlay();
            display_flush();
            last_draw = now;
            dirty = false;
        }
    }
}

/* ============================== MAIN ============================= */
void app_main(void)
{
    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        err = nvs_flash_init();
    }
    ESP_ERROR_CHECK(err);

#if BUZZER_GPIO >= 0
    gpio_config_t bz = { .pin_bit_mask = 1ULL << BUZZER_GPIO, .mode = GPIO_MODE_OUTPUT };
    ESP_ERROR_CHECK(gpio_config(&bz));
    gpio_set_level(BUZZER_GPIO, 0);
#endif

    display_init();
    display_clear();
    display_text_center(30, "SPIN", 3, false);
    display_text_center(58, "COATER", 2, false);
    display_text_center(100, "Armando ESC...", 1, false);
    display_flush();

    knob_init();
    progs_load();
    motor_init();                 // ~3 s armando el ESC (throttle 0)

    ESP_LOGI(TAG, "Listo. Programa P%d", s_cur + 1);
    xTaskCreatePinnedToCore(ui_task, "ui", 4096, NULL, 2, NULL, 0);
}
