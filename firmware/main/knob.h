/*
 * knob.h — Encoder rotatorio con botón (tipo KY-040): giro por PCNT (hardware), botón con antirrebote.
 */
#pragma once

#include <stdbool.h>

typedef enum {
    BTN_NONE = 0,
    BTN_SHORT,      // pulsación corta (al soltar)
    BTN_LONG,       // mantener pulsado >= KNOB_LONG_MS (se emite una vez, sin esperar a soltar)
} btn_event_t;

void knob_init(void);

// Clics del encoder desde la última llamada (+ = derecha, - = izquierda).
// *fast = true si se está girando rápido (para saltos grandes).
int knob_get_steps(bool *fast);

// Llamar periódicamente (cada ~20 ms) desde la misma tarea.
btn_event_t knob_get_button(void);
