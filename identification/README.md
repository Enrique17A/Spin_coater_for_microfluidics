# Firmware de identificación

Ejecuta ensayos en lazo abierto (curva estática, escalones y PRBS) y envía los datos por USB. Proyecto de ESP-IDF v6.1.

> [!IMPORTANT]
> Aquí el sensor está en el **GPIO 4**. En el firmware final está en el GPIO 32. Cambia `SENSOR_GPIO` en `main/Caracterizacion_2.c` si usas la conexión final.

Usa el `capture.py` de esta carpeta: el de `tools/` espera las columnas del firmware final.

```bash
python capture.py COM5 static_04.csv
```
