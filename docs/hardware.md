# Hardware

![Diagrama del sistema](img/diagrama_sistema.png)

## Componentes

| Componente | Modelo o especificación | Cantidad |
|---|---|---|
| Motor BLDC | SunnySky 1250 KV, 14 polos | 1 |
| ESC | F45A con firmware AM32, 3–6S, DShot600 | 1 |
| Microcontrolador | ESP32-WROOM-32 | 1 |
| Pantalla | OLED 1.5" 128×128, SH1107, I2C | 1 |
| Perilla | Encoder rotatorio KY-040 con pulsador | 1 |
| Buzzer | Módulo activo de 3 pines | 1 |
| Sensor de velocidad | Optoacoplador de ranura | 1 |
| Disco encoder | 30 ranuras, impreso en resina y pintado de negro | 1 |
| Resistencia | 4.7 kΩ (pull-up del sensor a 3.3 V) | 1 |
| Capacitor | 1 nF (filtro del sensor a GND) | 1 |
| Fuente del motor | 11.1 V, límite de 3 A | 1 |
| Alimentación del ESP32 | 5 V por USB | 1 |

Pendiente: costos, proveedores, planos del chuck y de la carcasa, y archivos STL.

<!-- FOTO 2: sube docs/img/electronica.jpg y quita las marcas de comentario
![Electrónica](img/electronica.jpg)
-->

## Conexiones del ESP32

| Función | GPIO | Notas |
|---|---|---|
| Señal del ESC | 18 | DShot600 por RMT |
| Sensor óptico | 32 | MCPWM capture; pull-up de 4.7 kΩ a 3.3 V y 1 nF a GND |
| OLED SDA | 21 | I2C, dirección 0x3C, 400 kHz |
| OLED SCL | 22 | |
| Perilla CLK | 25 | cuadratura leída por PCNT |
| Perilla DT | 26 | |
| Perilla SW | 27 | a GND al pulsar |
| Buzzer | 23 | |
| Interruptor de tapa | no instalado | se habilita con `LID_GPIO` en `motor_ctrl.c` |

- El GND del ESC, el del ESP32 y el del sensor deben ser común.
- Lleva el cable del sensor trenzado con GND y separado de las fases del motor.
- Con una fuente externa de 5 V se observaron reinicios del ESP32; por USB funciona bien.

<!-- FIGURA 3: sube docs/img/esquematico.png y quita las marcas de comentario
![Esquemático](img/esquematico.png)
-->

## Configuración del ESC (AM32)

| Parámetro | Valor |
|---|---|
| Variable PWM | desactivado |
| Frecuencia PWM | 24 kHz |
| Complementary PWM | activado |
| Running brake level | 10 |
| Brake on stop | desactivado |
| Sinusoidal startup | desactivado |
| Motor KV | 1220 |
| Polos | 14 |
| Timing | 15° |

El PWM variable deformaba la curva estática: compara `static_01.csv` (activado) con `static_02_nvpwm.csv` (desactivado) en [`data/identificacion`](../data/identificacion).

<!-- FIGURA 4: sube docs/img/am32.png (captura del configurador) y quita las marcas de comentario
![Configuración AM32](img/am32.png)
-->
