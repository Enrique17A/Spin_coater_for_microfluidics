import serial, time

puerto, baud = "COM4", 115200

with serial.Serial(puerto, baud, timeout=1) as s, open("datos_escalon_2.csv", "w") as f:
    s.dtr = False          # reinicia el ESP32 para que la secuencia parta de cero
    s.rts = True
    time.sleep(0.1)
    s.rts = False
    print("Capturando... (~45 s)")
    while True:
        l = s.readline().decode(errors="ignore").strip()
        if l.startswith("CSV,"):
            f.write(l[4:] + "\n")   # primera línea = encabezado: paso,t_ms,throttle,rpm
        if "Secuencia terminada" in l:
            break
print("Listo: datos_escalon_2.csv")