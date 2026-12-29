# Final firmware

ESP-IDF v6.1 project for the ESP32.

| File | Function |
|---|---|
| `main/spin_coater.c` | `app_main`, menu, screens and programs stored in NVS |
| `main/motor_ctrl.c`, `.h` | DShot, speed measurement, PI + feedforward, step sequence and safety |
| `main/display.c`, `.h`, `font5x7.h` | SH1107 display |
| `main/knob.c`, `.h` | knob and push button |
| `main/dshot_esc_encoder.c`, `.h` | DShot encoder by Espressif (Apache-2.0) |

`idf.py build` downloads the `espressif/esp_lcd_sh1107` component by itself. Pins are defined at the top of each file and summarized in [docs/hardware.md](../docs/hardware.md). The control is explained in [docs/control.md](../docs/control.md).
