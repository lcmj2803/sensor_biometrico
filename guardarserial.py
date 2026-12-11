import serial
import time
from datetime import datetime

PORT = "/dev/ttyUSB0"
BAUD = 115200
OUTPUT_FILE = "/home/lcmj2803/Sensor_Biometrico/rf_life_test.csv"

print(f"Abriendo {PORT}...")
ser = serial.Serial(PORT, BAUD, timeout=1)

# Importante para ESP32: evita que quede bloqueado por DTR/RTS
ser.setDTR(False)
ser.setRTS(False)

time.sleep(2)

print(f"Guardando en {OUTPUT_FILE}")
print("Presiona EN/RESET en el ESP32 si no aparecen datos.")
print("Ctrl+C para detener.\n")

with open(OUTPUT_FILE, "a", encoding="utf-8") as f:
    f.write(f"\n# Nueva captura: {datetime.now()}\n")
    f.flush()

    try:
        while True:
            raw = ser.readline()

            if raw:
                line = raw.decode("utf-8", errors="replace").strip()
                print(line)
                f.write(line + "\n")
                f.flush()

    except KeyboardInterrupt:
        print("\nCaptura detenida.")
    finally:
        ser.close()