# User guide

## Programming and running

1. Turn the device on and wait for the ESC to arm (about 3 s).
2. Turn the knob to move through the menu. Press to edit, turn to change the value and press to confirm. Press and hold to cancel.
3. Choose the program (P1 to P3), the number of steps and, for each step, speed, ramp and time.
4. Place and centre the substrate, and close the cover.
5. Go to `INICIAR`, press and choose `SI`.
6. When the program ends, the device brakes and returns to standby. It beeps 3 times.

To stop it while spinning, press the knob.

![Screens of the interface](img/display.png)

Renderings of the main screens. Top row: start-up, menu, editing a value, start selected and confirmation. Bottom row: holding the speed, ramping, finished, error and lid warning. The values are examples.

## On-screen text

The interface is in Spanish.

| On screen | Meaning |
|---|---|
| `Programa` / `Pasos` / `Editar paso` | program / number of steps / step to edit |
| `Acel` / `Tiempo` | ramp / time |
| `INICIAR` / `PARAR` | start / stop |
| `ARRANQUE` / `RAMPA` / `ESTABLE` / `FRENANDO` | starting / ramping / holding / braking |
| `TERMINADO` / `DETENIDO` | finished / stopped by the user |
| `TAPA ABIERTA` | lid open |

## Recommended ramp

| Speed | Ramp |
|---|---|
| up to 500 rpm | 200–300 rpm/s |
| 500–1000 rpm | 500 rpm/s |
| above 1000 rpm | up to 1000 rpm/s |

Avoid setpoints between 2950 and 3150 rpm.

## Logging a cycle

```bash
pip install pyserial
python tools/capture.py COM5 run_2000_a_1000.csv --timeout 1800
```

The script resets the ESP32 when it opens the port; with `--no-reset` it does not. It creates the CSV and a `_meta.txt` file with the control parameters and the program that was run. The format is described in [data/README.md](../data/README.md).

## Common problems

| Symptom | Probable cause |
|---|---|
| The motor starts briefly and stops | GND not shared, or voltage drop on the 5 V line |
| The display does not turn on and the device resets | I2C failure: check SDA, SCL and power |
| The speed oscillates near 3000 rpm | band to avoid with the current chuck |
