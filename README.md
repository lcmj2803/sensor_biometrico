# Sensor en banda X (sensor_rf)

Instrumento experimental que mide cambios en la potencia de RF recibida.
Un cambio de amplitud **no** demuestra por sí solo que haya una muestra biológica:
solo dice que cambió la potencia que llega al detector.

**Transmisión:** el ESP32 programa el ADF4351 (PLL + VCO) y un doblador externo ×2 lleva la salida a banda X.
**Recepción:** el AD8317 (detector logarítmico) convierte la potencia recibida en voltaje y el ADS1115 (ADC por I2C) la digitaliza para el ESP32.

## Contenido

| Ruta | Qué es |
|---|---|
| `firmware/sensor_rf/sensor_rf.ino` | Firmware v0.1 (2026-11-10). Control por puerto serie a 115200 baudios; escribe `help` para ver los comandos (frecuencia, TX, barridos, línea base, calibración). |
| `firmware/build/` | Binarios compilados del firmware (Arduino-ESP32 3.1.3). |
| `guardarserial.py` | Guarda en un CSV todo lo que llega por el puerto serie. |
| `rf_life_test.csv` | Primera prueba de vida (2026-06-22): barrido del ADF435x y lectura del AD8317. |
| `data_rf.ipynb` | Cuaderno de análisis (vacío por ahora). |
| `docs/articulo_JIC_2026_radiometro_sargazo.pdf` | Artículo «Radiómetro activo para la cuantificación de sargazo» (presentado en la primera ronda de la [JIC](https://iniciacioncientifica.utp.ac.pa/) 2026; JIC-Nacional 2026, X Congreso IESTEC). J. Espinosa, L. Merón, D. Bouche. |
| `docs/poster_radiometro_banda_x.pdf` | Póster A0 «Radiómetro en banda X para la cuantificación de biomasa de sargazo». |
| `assets/` | Figuras de la landing (`index.html`) tomadas del artículo y del póster: antena en HFSS, S11, VSWR, montaje. |

## Cómo correrlo

1. Abre `firmware/sensor_rf/sensor_rf.ino` en el Arduino IDE (placa ESP32 Dev Module, librería Adafruit ADS1X15) y súbelo.
2. Ajusta `PORT` en `guardarserial.py` y ejecuta `python3 guardarserial.py` para capturar los datos.

Pines: ADF4351 CLK=18, DATA=23, LE=5, MUXOUT=27; ADS1115 SDA=21, SCL=22.
