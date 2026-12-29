# Hardware

![System diagram](img/system_diagram.png)

## Components

| Component | Model or specification | Quantity |
|---|---|---|
| BLDC motor | SunnySky 1250 KV, 14 poles | 1 |
| ESC | F45A with AM32 firmware, 3–6S, DShot600 | 1 |
| Microcontroller | ESP32-WROOM-32 | 1 |
| Display | 1.5" OLED, 128×128, SH1107, I2C | 1 |
| Knob | KY-040 rotary encoder with push button | 1 |
| Buzzer | 3-pin active module | 1 |
| Speed sensor | Slotted optocoupler | 1 |
| Encoder disc | 30 slots, resin printed and painted black | 1 |
| Resistor | 4.7 kΩ (sensor pull-up to 3.3 V) | 1 |
| Capacitor | 1 nF (sensor filter) | 1 |
| Resistor | 47 Ω (in series with the buzzer signal) | 1 |
| Motor supply | 11.1 V, 3 A limit | 1 |
| ESP32 supply | 5 V over USB | 1 |

Pending: costs, suppliers, chuck and enclosure drawings, and STL files.

<!-- PHOTO 2: upload docs/img/electronics.jpg and remove the comment marks
![Electronics](img/electronics.jpg)
-->

## ESP32 connections

![Wiring diagram](img/wiring.png)

The signal pins are the ones defined in the firmware. The supply pins come from the [schematic](#schematic).

| Function | GPIO | Notes |
|---|---|---|
| ESC signal | 18 | DShot600 over RMT |
| Optical sensor | 32 | MCPWM capture; 4.7 kΩ pull-up to 3.3 V and 1 nF to GND |
| OLED SDA | 21 | I2C, address 0x3C, 400 kHz; module powered at 5 V |
| OLED SCL | 22 | |
| Knob CLK | 25 | quadrature read by PCNT |
| Knob DT | 26 | |
| Knob SW | 27 | to GND when pressed |
| Buzzer | 23 | through 47 Ω; module powered at 3.3 V |
| Lid switch | not installed | enabled with `LID_GPIO` in `motor_ctrl.c` |

- The ESC, the ESP32 and the sensor must share a common GND.
- Twist the sensor cable with GND and keep it away from the motor phases.
- With an external 5 V supply the ESP32 was seen to reset; over USB it works well.

## Schematic

![Schematic, version 1](img/schematic.png)

[Full sheet](img/schematic_full.png). `U2` is the optical sensor, `ENC` the knob, `DS` the display and `BUZ` the buzzer. `VCC` is 3.3 V.

> [!WARNING]
> Version 1 of the schematic does not match the firmware in one connection, and differs from the wiring diagram in another:
>
> - **Buzzer:** the `S_B` net goes to pin 23 of the board, which is TX (GPIO 1, the serial output). The firmware drives the buzzer from **GPIO 23**, which is pin 21 of the board. Connect `S_B` to IO23.
> - **Capacitor C2:** it is drawn between the sensor output and 3.3 V. The wiring diagram shows it between the sensor output and GND.

## ESC configuration (AM32)

| Parameter | Value |
|---|---|
| Variable PWM | off |
| PWM frequency | 24 kHz |
| Complementary PWM | on |
| Running brake level | 10 |
| Brake on stop | off |
| Sinusoidal startup | off |
| Motor KV | 1260 |
| Poles | 14 |
| Timing | 15° |
| Stuck rotor protection | on |
| Temperature and current limits | disabled |

Variable PWM distorted the static curve: compare `static_01.csv` (on) with `static_02_nvpwm.csv` (off) in [`data/identification`](../data/identification).

![AM32 configurator](img/am32.png)

The screenshot was taken before the last change: startup power was later raised above the 100 % shown.
