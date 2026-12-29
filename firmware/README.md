# Firmware final

Proyecto de ESP-IDF v6.1 para ESP32.

| Archivo | Función |
|---|---|
| `main/spin_coater.c` | `app_main`, menú, pantallas y programas guardados en NVS |
| `main/motor_ctrl.c`, `.h` | DShot, medición de velocidad, PI + feedforward, secuencia de pasos y seguridad |
| `main/display.c`, `.h`, `font5x7.h` | pantalla SH1107 |
| `main/knob.c`, `.h` | perilla y pulsador |
| `main/dshot_esc_encoder.c`, `.h` | codificador DShot de Espressif (Apache-2.0) |

`idf.py build` descarga solo el componente `espressif/esp_lcd_sh1107`. Los pines se definen al inicio de cada archivo y están resumidos en [docs/hardware.md](../docs/hardware.md). El control se explica en [docs/control.md](../docs/control.md).
