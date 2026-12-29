# Guía de uso

## Programar y ejecutar

1. Enciende el equipo y espera a que el ESC se arme (unos 3 s).
2. Gira la perilla para moverte por el menú. Pulsa para editar, gira para cambiar el valor y pulsa para confirmar. Mantén pulsado para cancelar.
3. Elige el programa (P1 a P3), el número de pasos y, para cada paso, velocidad, rampa y tiempo.
4. Coloca y centra el sustrato, y cierra la cubierta.
5. Ve a `INICIAR`, pulsa y elige `SI`.
6. Al terminar, el equipo frena y vuelve a la espera. Suenan 3 pitidos.

Para detenerlo durante el giro, pulsa la perilla.

<!-- FOTO 5: sube docs/img/pantalla.jpg y quita las marcas de comentario
![Pantalla](img/pantalla.jpg)
-->

## Rampa recomendada

| Velocidad | Rampa |
|---|---|
| hasta 500 rpm | 200–300 rpm/s |
| 500–1000 rpm | 500 rpm/s |
| más de 1000 rpm | hasta 1000 rpm/s |

Evita consignas entre 2950 y 3150 rpm.

## Registrar un ciclo

```bash
pip install pyserial
python tools/capture.py COM5 run_2000_a_1000.csv --timeout 1800
```

El script reinicia el ESP32 al abrir el puerto. Con `--no-reset` no lo hace. Genera el CSV y un archivo `_meta.txt` con los parámetros del control y el programa ejecutado. El formato está en [data/README.md](../data/README.md).

## Problemas frecuentes

| Síntoma | Causa probable |
|---|---|
| El motor arranca un poco y se detiene | GND no común o caída de tensión en los 5 V |
| La pantalla no enciende y el equipo se reinicia | falla del I2C: revisa SDA, SCL y alimentación |
| La velocidad oscila cerca de 3000 rpm | banda a evitar con el chuck actual |
