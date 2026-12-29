# Measured data

All tests use a sampling period of 10 ms and an encoder with 30 pulses per revolution. Each CSV has a `_meta.txt` file with the ESP32 output and the test parameters. The messages in those files are in Spanish, as printed by the firmware (`paso` = step, `Programa` / `Receta` = program / recipe).

## `identification/` (open loop)

Columns: `k, t_us, seg, thr, rpm, edges`.

| File | Test |
|---|---|
| `static_01` | static curve with variable PWM enabled in the ESC |
| `static_02_nvpwm` | static curve with variable PWM disabled; used for the model |
| `static_03_test_h` | static curve without chuck |
| `steps_01`, `steps_02_nvpwm` | steps; `steps_02_nvpwm` is used for the model |
| `prbs_01`, `prbs_02_nvpwm` | PRBS signal; `prbs_02_nvpwm` is used for validation |

## `control/` (closed loop, 10-step recipe)

| File | Control |
|---|---|
| `control_01` | PI only |
| `control_02_ff` | PI + static feedforward |
| `control_03_ff_wxlr8` | PI + static and acceleration feedforward |

## `runs/` (final firmware)

`run_<rpm>_a_<ramp>.csv`: 30 s at the given speed. `run_01` is a first run at 500 rpm with 1000 rpm/s, with a larger start peak than `run_500_a_1000`.

Columns in `control/` and `runs/`: `k, t_us, step, mode, target, ref, rpm, rpm_raw, thr, integ`. Mode is 0 = stopped, 1 = start kick, 2 = control, 3 = fault. While coasting to a stop (mode 0) there are isolated false readings from the sensor.
