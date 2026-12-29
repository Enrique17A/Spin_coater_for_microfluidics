# Spin coater for microfluidics

Open-source, low-cost spin coater for thin films and PDMS membranes used in microfluidics. It combines a BLDC motor with an ESC, a 3D-printed optical encoder and an ESP32 that controls the speed in closed loop.

<!-- PHOTO 1: upload docs/img/device.jpg and remove the comment marks around the next line
![Assembled spin coater](docs/img/device.jpg)
-->

![System diagram](docs/img/system_diagram.png)

## Features

| | |
|---|---|
| Programmable speed | 180 to 3200 rpm (avoid 2950–3150 rpm, see [limitations](#limitations)) |
| Ramp | 50 to 1000 rpm/s |
| Programs | 3 stored in memory, up to 5 steps each (rpm, ramp, time) |
| Time per step | 1 s to 60 min, counted from the moment the ramp reaches the setpoint |
| Steady-state variation | standard deviation of 0.3 to 1.5 rpm, outside the band to avoid |
| Interface | OLED display, knob with push button and buzzer (on-screen text in Spanish) |
| Logging | every cycle is sent over USB and saved as CSV |

## Results

![Complete cycles](docs/img/runs.png)

| Setpoint | Ramp | Peak after the ramp | Time to ±2 % | Mean ± std. dev. |
|---|---|---|---|---|
| 500 rpm | 300 rpm/s | +0.5 % | 0.04 s | 500.0 ± 1.5 rpm |
| 500 rpm | 1000 rpm/s | +15.4 % | 0.98 s | 500.0 ± 1.5 rpm |
| 800 rpm | 500 rpm/s | +2.1 % | 0.07 s | 800.0 ± 1.1 rpm |
| 1200 rpm | 1000 rpm/s | +2.8 % | 0.47 s | 1200.0 ± 0.4 rpm |
| 1600 rpm | 1000 rpm/s | +2.1 % | 0.06 s | 1600.0 ± 0.3 rpm |
| 2000 rpm | 1000 rpm/s | +1.8 % | 0 s | 2000.0 ± 0.3 rpm |
| 2600 rpm | 1000 rpm/s | +1.2 % | 0 s | 2600.0 ± 0.6 rpm |
| 3000 rpm | 1000 rpm/s | +2.9 % | does not settle | 2999.5 ± 29.6 rpm |
| 3200 rpm | 1000 rpm/s | +0.1 % | 0 s | 3200.1 ± 0.6 rpm |

One run per condition, measured with the device's own encoder. Peak and time are counted from the end of the ramp; mean and standard deviation exclude the first 3 s. Verification with an independent tachometer is still pending.

## Quick start

1. Assemble the electronics as described in [docs/hardware.md](docs/hardware.md).
2. Build and flash the firmware with ESP-IDF v6.1:

   ```bash
   cd firmware
   idf.py build
   idf.py -p COM5 flash
   ```

3. Choose a program with the knob, press `INICIAR` (start) and confirm. While spinning, one press stops the device.
4. To log a cycle on the computer:

   ```bash
   pip install pyserial
   python tools/capture.py COM5 my_run.csv
   ```

The full guide is in [docs/usage.md](docs/usage.md).

> [!WARNING]
> This device has parts that spin at thousands of rpm and no lid switch installed. Use it with a closed cover and eye protection, and check that the chuck and the substrate are held firmly before every cycle.

## Repository contents

| Folder | Contents |
|---|---|
| [`firmware/`](firmware) | Final firmware: control, interface and programs |
| [`identification/`](identification) | Firmware for the identification tests (static curve, steps, PRBS) |
| [`data/`](data) | Measured data in CSV, with metadata |
| [`matlab/`](matlab) | Plant identification, PI design and run analysis |
| [`tools/`](tools) | Serial capture and figure generation |
| [`docs/`](docs) | Hardware, control, usage and figures |
| [`archive/`](archive) | Previous versions, kept only as history |

## How the control was designed

The PI was calculated from a model measured on the device itself: G(s) = 6.766·e^(−0.009s) / (0.300s + 1), in rpm per throttle unit. A static feedforward and an acceleration feedforward were added to follow the ramps. The procedure, the data and the margins are in [docs/control.md](docs/control.md).

![Control loop](docs/img/control_loop.png)

## Limitations

- **2950 to 3150 rpm band.** With the current chuck the speed oscillates: at 3000 rpm the standard deviation rises to 30 rpm, with peaks of up to 88 rpm. It does not appear without the chuck, which points to imbalance or to the stiffness of the mounting. The default program P2 includes a step at 3000 rpm: change it before using it.
- **Maximum of 3200 rpm.** This is the limit tested in closed loop. In open loop with the chuck, the speed levels off near 3700 rpm.
- **Fast ramps at low speed.** At 500 rpm with 1000 rpm/s there is a 15 % peak; with 300 rpm/s it disappears.
- **Film thickness.** This repository does not include thickness measurements yet.

## License

The project is distributed under the [MIT](LICENSE) license. It includes third-party material:

- `dshot_esc_encoder.c` and `dshot_esc_encoder.h`, by Espressif Systems, under [Apache-2.0](LICENSES/Apache-2.0.txt).
- The font in `font5x7.h`, taken from luma.core, under [MIT](LICENSES/luma.core-MIT.txt).
