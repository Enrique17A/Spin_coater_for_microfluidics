/*
 * knob.h — Rotary encoder with button (KY-040 type): rotation by PCNT (hardware), debounced button.
 */
#pragma once

#include <stdbool.h>

typedef enum {
    BTN_NONE = 0,
    BTN_SHORT,      // short press (on release)
    BTN_LONG,       // held for >= KNOB_LONG_MS (emitted once, without waiting for release)
} btn_event_t;

void knob_init(void);

// Encoder detents since the last call (+ = right, - = left).
// *fast = true if the knob is turning fast (for large jumps).
int knob_get_steps(bool *fast);

// Call periodically (every ~20 ms) from the same task.
btn_event_t knob_get_button(void);
