# Spin coater for microfluidics

Spin coater abierto y de bajo costo para depositar películas delgadas y membranas de PDMS para microfluídica. Usa un motor BLDC con ESC, un encoder óptico impreso en 3D y un ESP32 que controla la velocidad en lazo cerrado.

*Open-source, low-cost spin coater for thin films and PDMS membranes: BLDC motor, optical encoder and ESP32 closed-loop speed control (PI + feedforward) designed from an identified plant model. Documentation is in Spanish.*

<!-- FOTO 1: sube docs/img/equipo.jpg y quita las marcas de comentario de la línea siguiente
![Spin coater ensamblado](docs/img/equipo.jpg)
-->

![Diagrama del sistema](docs/img/diagrama_sistema.png)

## Características

| | |
|---|---|
| Velocidad programable | 180 a 3200 rpm (evitar 2950–3150 rpm, ver [limitaciones](#limitaciones)) |
| Rampa | 50 a 1000 rpm/s |
| Programas | 3 guardados en memoria, de hasta 5 pasos (rpm, rampa, tiempo) |
| Tiempo por paso | 1 s a 60 min, contado desde que la rampa llega a la consigna |
| Variación en régimen | desviación estándar de 0.3 a 1.5 rpm, fuera de la banda a evitar |
| Interfaz | pantalla OLED, perilla con pulsador y buzzer |
| Registro | cada ciclo se envía por USB y se guarda en CSV |

## Resultados

![Ciclos completos](docs/img/corridas.png)

| Consigna | Rampa | Pico tras la rampa | Tiempo a ±2 % | Media ± desv. est. |
|---|---|---|---|---|
| 500 rpm | 300 rpm/s | +0.5 % | 0.04 s | 500.0 ± 1.5 rpm |
| 500 rpm | 1000 rpm/s | +15.4 % | 0.98 s | 500.0 ± 1.5 rpm |
| 800 rpm | 500 rpm/s | +2.1 % | 0.07 s | 800.0 ± 1.1 rpm |
| 1200 rpm | 1000 rpm/s | +2.8 % | 0.47 s | 1200.0 ± 0.4 rpm |
| 1600 rpm | 1000 rpm/s | +2.1 % | 0.06 s | 1600.0 ± 0.3 rpm |
| 2000 rpm | 1000 rpm/s | +1.8 % | 0 s | 2000.0 ± 0.3 rpm |
| 2600 rpm | 1000 rpm/s | +1.2 % | 0 s | 2600.0 ± 0.6 rpm |
| 3000 rpm | 1000 rpm/s | +2.9 % | no se estabiliza | 2999.5 ± 29.6 rpm |
| 3200 rpm | 1000 rpm/s | +0.1 % | 0 s | 3200.1 ± 0.6 rpm |

Una corrida por condición, medida con el encoder del propio equipo. El pico y el tiempo se cuentan desde el fin de la rampa; la media y la desviación excluyen los primeros 3 s. Falta la verificación con un tacómetro independiente.

## Uso rápido

1. Arma la electrónica según [docs/hardware.md](docs/hardware.md).
2. Compila y graba el firmware con ESP-IDF v6.1:

   ```bash
   cd firmware
   idf.py build
   idf.py -p COM5 flash
   ```

3. Elige un programa con la perilla, pulsa `INICIAR` y confirma. Durante el giro, una pulsación detiene el equipo.
4. Para registrar un ciclo en la computadora:

   ```bash
   pip install pyserial
   python tools/capture.py COM5 mi_corrida.csv
   ```

La guía completa está en [docs/uso.md](docs/uso.md).

> [!WARNING]
> Es un equipo con partes que giran a miles de rpm y no tiene interruptor de tapa instalado. Úsalo con una cubierta cerrada y protección ocular, y revisa la sujeción del chuck y del sustrato antes de cada ciclo.

## Contenido del repositorio

| Carpeta | Contenido |
|---|---|
| [`firmware/`](firmware) | Firmware final: control, interfaz y programas |
| [`identification/`](identification) | Firmware de los ensayos de identificación (curva estática, escalones, PRBS) |
| [`data/`](data) | Datos medidos en CSV, con sus metadatos |
| [`matlab/`](matlab) | Identificación de la planta, diseño del PI y análisis de corridas |
| [`tools/`](tools) | Captura por puerto serie y generación de figuras |
| [`docs/`](docs) | Hardware, control, uso y figuras |
| [`archive/`](archive) | Versiones anteriores, solo como historial |

## Cómo se diseñó el control

El PI se calculó a partir de un modelo medido en el propio equipo: G(s) = 6.766·e^(−0.009s) / (0.300s + 1), en rpm por unidad de throttle. Se le agregó un feedforward estático y uno de aceleración para seguir las rampas. El procedimiento, los datos y los márgenes están en [docs/control.md](docs/control.md).

![Lazo de control](docs/img/lazo_control.png)

## Limitaciones

- **Banda de 2950 a 3150 rpm.** Con el chuck actual la velocidad oscila: a 3000 rpm la desviación estándar sube a 30 rpm, con picos de hasta 88 rpm. No aparece sin chuck, lo que apunta al desbalance o a la rigidez del montaje. El programa P2 de fábrica incluye un paso a 3000 rpm: cámbialo antes de usarlo.
- **Máximo de 3200 rpm.** Es el límite probado en lazo cerrado. En lazo abierto y con chuck, la velocidad se estanca cerca de 3700 rpm.
- **Rampas rápidas a baja velocidad.** A 500 rpm con 1000 rpm/s hay un pico del 15 %; con 300 rpm/s desaparece.
- **Espesor de película.** Aún no hay mediciones propias publicadas en este repositorio.

## Licencia

El proyecto se distribuye con licencia [MIT](LICENSE). Los archivos `dshot_esc_encoder.c` y `dshot_esc_encoder.h` son de Espressif Systems y conservan su licencia [Apache-2.0](LICENSES/Apache-2.0.txt).
