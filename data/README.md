# Datos medidos

Todos los ensayos usan un periodo de muestreo de 10 ms y un encoder de 30 pulsos por vuelta. Cada CSV tiene un `_meta.txt` con la salida del ESP32 y los parámetros del ensayo.

## `identificacion/` (lazo abierto)

Columnas: `k, t_us, seg, thr, rpm, edges`.

| Archivo | Ensayo |
|---|---|
| `static_01` | curva estática con PWM variable activado en el ESC |
| `static_02_nvpwm` | curva estática con PWM variable desactivado; es la que usa el modelo |
| `static_03_test_h` | curva estática sin chuck |
| `steps_01`, `steps_02_nvpwm` | escalones; `steps_02_nvpwm` es la que usa el modelo |
| `prbs_01`, `prbs_02_nvpwm` | señal PRBS; `prbs_02_nvpwm` es la que usa la validación |

## `control/` (lazo cerrado, receta de 10 pasos)

| Archivo | Control |
|---|---|
| `control_01` | solo PI |
| `control_02_ff` | PI + feedforward estático |
| `control_03_ff_wxlr8` | PI + feedforward estático y de aceleración |

## `corridas/` (firmware final)

`run_<rpm>_a_<rampa>.csv`: 30 s a la velocidad indicada. `run_01` es una primera corrida a 500 rpm con 1000 rpm/s, con un pico de arranque mayor que `run_500_a_1000`.

Columnas de `control/` y `corridas/`: `k, t_us, step, mode, target, ref, rpm, rpm_raw, thr, integ`. El modo es 0 = detenido, 1 = impulso de arranque, 2 = control, 3 = error. Durante la parada por inercia (modo 0) hay lecturas falsas aisladas del sensor.
