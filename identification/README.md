# Identification firmware

Runs open-loop tests (static curve, steps and PRBS) and sends the data over USB. ESP-IDF v6.1 project.

> [!IMPORTANT]
> Here the sensor is on **GPIO 4**. In the final firmware it is on GPIO 32. Change `SENSOR_GPIO` in `main/Caracterizacion_2.c` if you use the final wiring.

Use the `capture.py` in this folder: the one in `tools/` expects the columns of the final firmware.

```bash
python capture.py COM5 static_04.csv
```
