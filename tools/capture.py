#!/usr/bin/env python3
"""
capture.py — saves the serial output of the spin coater to a CSV file.

Usage:
    python capture.py COM5 static_01.csv            # Windows
    python capture.py /dev/ttyUSB0 steps_01.csv --baud 921600

By default it resets the ESP32 when opening the port (through RTS->EN) so that the capture
starts at boot. Use --no-reset if you prefer to press EN by hand.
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
    ap.add_argument("--timeout", type=float, default=600, help="maximum capture time [s]")
    args = ap.parse_args()

    ser = serial.Serial()
    ser.port = args.port
    ser.baudrate = args.baud
    ser.timeout = 1
    ser.dtr = False          # keeps the board from entering bootloader mode on open
    ser.rts = False
    ser.open()

    if not args.no_reset:
        ser.rts = True       # EN = 0
        time.sleep(0.1)
        ser.rts = False      # EN = 1 -> normal boot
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
                    meta.write(line + "\n")      # metadata goes to its own file: the CSV stays clean
                elif line.startswith("H,"):
                    f.write(line[2:] + "\n")        # column names
                    got_header = True
                elif line.startswith("D,") and got_header:
                    f.write(line[2:] + "\n")
                    n += 1
                    if n % 100 == 0:
                        p = line.split(",")
                        print(f"\r{n:6d} samples | step {p[3]:>2} | ref {float(p[6]):7.1f} | rpm {float(p[7]):7.1f} | thr {p[9]:>4}",
                              end="", flush=True)
                elif line.startswith("END"):
                    drops = line.split(",")[1] if "," in line else "?"
                    print(f"\nDone. {n} samples, {drops} dropped on the ESP32.")
                    break
                else:
                    print(line)                      # ESP_LOG output, errors, etc.
                    meta.write(line + "\n")
        except KeyboardInterrupt:
            print("\nInterrupted by the user — the partial CSV has been saved.")
    ser.close()
    print(f"Saved to {args.out}")


if __name__ == "__main__":
    sys.exit(main())
