/*
 * motor_ctrl.h — Control de velocidad del spin coater (DShot + encoder óptico + PI con feedforward)
 *
 * La tarea de control corre sola cada 10 ms. El resto del programa (interfaz, pantalla) solo:
 *   - le pasa un programa con motor_start()
 *   - le pide parar con motor_stop()
 *   - lee el estado con motor_get_status()
 */
#pragma once

#include <stdint.h>
#include <stdbool.h>

/* ===================== LÍMITES DEL PROGRAMA ======================= */
// Rango probado en lazo cerrado con el chuck actual (control_03): 176 ... 3182 rpm, rampas <= 1000 rpm/s
#define PROG_MAX_STEPS      5
#define RPM_SET_MIN         180
#define RPM_SET_MAX         3200
#define ACC_SET_MIN         50        // rpm/s
#define ACC_SET_MAX         1000      // rpm/s
#define TIME_SET_MIN        1         // s
#define TIME_SET_MAX        3600      // s

typedef struct {
    uint16_t rpm;       // velocidad objetivo [rpm]
    uint16_t accel;     // rampa para llegar a esta velocidad [rpm/s] (subida o bajada)
    uint16_t time_s;    // tiempo a velocidad constante [s], cuenta desde que la rampa llega
} prog_step_t;

typedef struct {
    uint8_t     n_steps;                  // 1..PROG_MAX_STEPS
    prog_step_t step[PROG_MAX_STEPS];
} program_t;

typedef enum {
    PH_IDLE = 0,    // standby: motor apagado, ESC armado
    PH_START,       // golpe de arranque (sin sensores el motor necesita un empujón)
    PH_RAMP,        // rampa hacia la velocidad del paso
    PH_HOLD,        // velocidad constante, contando el tiempo del paso
    PH_BRAKE,       // frenado final (rampa a 0 y luego parada por inercia)
    PH_FAULT,       // error: motor detenido por seguridad
} motor_phase_t;

typedef enum {
    FLT_NONE = 0,
    FLT_NO_START,   // no arrancó tras varios intentos
    FLT_OVERSPEED,  // rpm medida imposible (> RPM_ABORT)
    FLT_LID,        // se abrió la tapa durante el giro
} motor_fault_t;

typedef struct {
    motor_phase_t phase;
    motor_fault_t fault;
    bool     aborted;       // el último ciclo se detuvo con STOP (no terminó solo)
    uint8_t  step;          // paso actual (0..n_steps-1)
    uint8_t  n_steps;
    float    target;        // velocidad objetivo del paso [rpm]
    float    ref;           // referencia de la rampa [rpm]
    float    rpm;           // velocidad medida (filtrada) [rpm]
    uint16_t thr;           // throttle DShot enviado
    uint32_t hold_ms;       // tiempo transcurrido a velocidad constante en este paso
    uint32_t hold_total_ms; // tiempo programado del paso
    uint32_t run_ms;        // tiempo desde que se pulsó INICIAR
} motor_status_t;

// Inicializa DShot, sensor y la tarea de control. Bloquea ~3 s mientras arma el ESC.
void motor_init(void);

// Inicia un ciclo. Devuelve false si no se puede (ya está girando, error pendiente, tapa abierta).
bool motor_start(const program_t *p);

// Pide detener el ciclo actual (frena con rampa y luego por inercia).
void motor_stop(void);

// Borra un error ya mostrado al usuario (vuelve a standby).
void motor_clear_fault(void);

void motor_get_status(motor_status_t *s);

// true si hay interruptor de tapa configurado y la tapa está abierta
bool motor_lid_open(void);

// Tiempo aproximado total de un programa (rampas + tiempos + frenado) [s]
uint32_t program_estimate_s(const program_t *p);
