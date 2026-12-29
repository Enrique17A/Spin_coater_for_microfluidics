/*
 * motor_ctrl.h — Spin coater speed control (DShot + optical encoder + PI with feedforward)
 *
 * The control task runs on its own every 10 ms. The rest of the program (interface, display) only:
 *   - hands it a program with motor_start()
 *   - asks it to stop with motor_stop()
 *   - reads its state with motor_get_status()
 */
#pragma once

#include <stdint.h>
#include <stdbool.h>

/* ========================= PROGRAM LIMITS ========================= */
// Range tested in closed loop with the current chuck (control_03): 176 ... 3182 rpm, ramps <= 1000 rpm/s
#define PROG_MAX_STEPS      5
#define RPM_SET_MIN         180
#define RPM_SET_MAX         3200
#define ACC_SET_MIN         50        // rpm/s
#define ACC_SET_MAX         1000      // rpm/s
#define TIME_SET_MIN        1         // s
#define TIME_SET_MAX        3600      // s

typedef struct {
    uint16_t rpm;       // target speed [rpm]
    uint16_t accel;     // ramp used to reach this speed [rpm/s] (up or down)
    uint16_t time_s;    // time at constant speed [s], counted from the moment the ramp arrives
} prog_step_t;

typedef struct {
    uint8_t     n_steps;                  // 1..PROG_MAX_STEPS
    prog_step_t step[PROG_MAX_STEPS];
} program_t;

typedef enum {
    PH_IDLE = 0,    // standby: motor off, ESC armed
    PH_START,       // start kick (a sensorless motor needs a push)
    PH_RAMP,        // ramp towards the step speed
    PH_HOLD,        // constant speed, counting the step time
    PH_BRAKE,       // final braking (ramp to 0, then coasting to a stop)
    PH_FAULT,       // fault: motor stopped for safety
} motor_phase_t;

typedef enum {
    FLT_NONE = 0,
    FLT_NO_START,   // did not start after several attempts
    FLT_OVERSPEED,  // impossible measured rpm (> RPM_ABORT)
    FLT_LID,        // the lid was opened while spinning
} motor_fault_t;

typedef struct {
    motor_phase_t phase;
    motor_fault_t fault;
    bool     aborted;       // the last cycle was stopped with STOP (it did not finish on its own)
    uint8_t  step;          // current step (0..n_steps-1)
    uint8_t  n_steps;
    float    target;        // target speed of the step [rpm]
    float    ref;           // ramp reference [rpm]
    float    rpm;           // measured speed (filtered) [rpm]
    uint16_t thr;           // DShot throttle sent
    uint32_t hold_ms;       // time elapsed at constant speed in this step
    uint32_t hold_total_ms; // programmed time of the step
    uint32_t run_ms;        // time since INICIAR (start) was pressed
} motor_status_t;

// Initializes DShot, the sensor and the control task. Blocks for ~3 s while the ESC arms.
void motor_init(void);

// Starts a cycle. Returns false if it cannot (already spinning, pending fault, lid open).
bool motor_start(const program_t *p);

// Requests a stop of the current cycle (ramp braking, then coasting).
void motor_stop(void);

// Clears a fault already shown to the user (back to standby).
void motor_clear_fault(void);

void motor_get_status(motor_status_t *s);

// true if a lid switch is configured and the lid is open
bool motor_lid_open(void);

// Approximate total duration of a program (ramps + times + braking) [s]
uint32_t program_estimate_s(const program_t *p);
