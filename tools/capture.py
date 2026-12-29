#!/usr/bin/env python3
"""
capture.py — captura el experimento de identificación del spin coater a CSV.

Uso:
    python capture.py COM5 static_01.csv            # Windows
    python capture.py /dev/ttyUSB0 steps_01.csv --baud 921600

Por defecto resetea el ESP32 al abrir el puerto (vía RTS->EN) para que la captura
empiece desde el arranque. Usa --no-reset si prefieres pulsar EN a mano.
"""
import argparse
import sys
import time

import serial  # pip install pyserial


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("port")
    ap.add_argument("out")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--no-reset", action="store_true")
    ap.add_argument("--timeout", type=float, default=600, help="seg. máximos de captura")
    args = ap.parse_args()

    ser = serial.Serial()
    ser.port = args.port
    ser.baudrate = args.baud
    ser.timeout = 1
    ser.dtr = False          # evita que al abrir quede en modo bootloader
    ser.rts = False
    ser.open()

    if not args.no_reset:
        ser.rts = True       # EN = 0
        time.sleep(0.1)
        ser.rts = False      # EN = 1 -> arranque normal
    ser.reset_input_buffer()

    n = 0
    t_start = time.time()
    got_header = False
    meta_path = args.out.rsplit(".", 1)[0] + "_meta.txt"
    with open(args.out, "w", newline="") as f, open(meta_path, "w") as meta:
        try:
            while time.time() - t_start < args.timeout:
                raw = ser.readline()
                if not raw:
                    continue
                line = raw.decode("utf-8", errors="replace").strip()
                if line.startswith("#"):
                    print(line)
                    meta.write(line + "\n")      # metadatos aparte: el CSV queda limpio
                elif line.startswith("H,"):
                    f.write(line[2:] + "\n")        # k,t_us,seg,thr,rpm,edges
                    got_header = True
                elif line.startswith("D,") and got_header:
                    f.write(line[2:] + "\n")
                    n += 1
                    if n % 100 == 0:
                        p = line.split(",")
                        print(f"\r{n:6d} muestras | paso {p[3]:>2} | ref {float(p[6]):7.1f} | rpm {float(p[7]):7.1f} | thr {p[9]:>4}",
                              end="", flush=True)
                elif line.startswith("END"):
                    drops = line.split(",")[1] if "," in line else "?"
                    print(f"\nFin. {n} muestras, {drops} descartadas en el ESP32.")
                    break
                else:
                    print(line)                      # logs ESP_LOG, errores, etc.
                    meta.write(line + "\n")
        except KeyboardInterrupt:
            print("\nInterrumpido por el usuario — el CSV parcial queda guardado.")
    ser.close()
    print(f"Guardado en {args.out}")


if __name__ == "__main__":
    sys.exit(main())
