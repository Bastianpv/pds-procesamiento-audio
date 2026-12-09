# Procesamiento de audio en tiempo real sobre ESP32-S3

Proyecto del curso 543 728 – Procesamiento Digital de Señales, Universidad de Concepción (2026).
Grupo 7: Bastián Parra Valenzuela, Matías Vargas, Gonzalo García Golarte y José Espinoza.

Sistema que capta audio con un micrófono I2S, lo procesa en un ESP32-S3 a 16 kHz y lo reproduce por un amplificador I2S. Se desarrolló en tres etapas:

1. **Setup y sistemas lineales:** loopback, eco por convolución y control con potenciómetro.
2. **FFT y análisis:** FFT de 512 puntos con ventana de Hann y detección de tono.
3. **Filtros FIR e IIR:** pasa-bajos en vivo, seleccionables con un botón.

## Estructura del repositorio

| Ruta | Contenido |
| --- | --- |
| `main/main.c` | Etapa 1 (ESP-IDF): loopback I2S, eco y control con ADS1115 |
| `CMakeLists.txt`, `main/CMakeLists.txt`, `main/idf_component.yml` | Proyecto ESP-IDF y dependencias |
| `etapa3/pds-procesamiento-audio.ino` | Sistema integrado (Arduino-ESP32): FFT, detección de tono, FIR, IIR y mediciones |
| `MATLAB/Etapa1_DSP_ESP32.m` | Validación de la Etapa 1 |
| `MATLAB/Proyecto_DSP_Completo_Final.m` | Validación completa de las Etapas 1 a 3 (MATLAB base, sin toolboxes) |
| `.devcontainer/` | Contenedor de desarrollo con ESP-IDF |

## Hardware

- ESP32-S3 (placa de desarrollo)
- Micrófono INMP441 (I2S)
- Amplificador MAX98357A con parlante (I2S)
- ADS1115 (I2C) con un potenciómetro en A0
- Pulsador (solo Etapa 3)

Las dos versiones del firmware usan pines distintos:

| Señal | Etapa 1 (ESP-IDF) | Etapa 3 (Arduino) |
| --- | --- | --- |
| INMP441 BCK / WS / SD | GPIO 47 / 45 / 46 | GPIO 12 / 11 / 10 |
| MAX98357A BCLK / LRC / DIN | GPIO 5 / 6 / 7 | GPIO 17 / 16 / 15 |
| ADS1115 SDA / SCL | GPIO 8 / 9 | GPIO 8 / 9 |
| Pulsador (a GND) | — | GPIO 4 |

## Etapa 1: compilar y usar (ESP-IDF)

Requiere ESP-IDF 5.x. Las dependencias (`embedblocks/i2s_mic`, `embedblocks/i2s_spk`, `esp-idf-lib/ads111x`) se descargan solas con el gestor de componentes.

```bash
idf.py set-target esp32s3
idf.py build
idf.py -p <PUERTO> flash monitor
```

- Con `#define ENABLE_ECHO 0` (por defecto en `main/main.c`), el potenciómetro controla la ganancia entre 0 y 2.
- Con `#define ENABLE_ECHO 1`, se activa el eco `y[n] = x[n] + 0,6·x[n−D]` y el potenciómetro fija el retardo entre 0 y 500 ms.

## Etapa 3: compilar y usar (Arduino IDE)

1. Instalar el core **esp32** de Espressif (incluye `ESP_I2S.h`) y la librería **Adafruit ADS1X15**.
2. Abrir `etapa3/pds-procesamiento-audio.ino`, elegir la placa *ESP32S3 Dev Module* y cargar.
3. Abrir el monitor serie a **115200 baudios**.

Controles:

- **Pulsación corta:** procesamiento directo → FIR → IIR.
- **Pulsación larga (≥ 800 ms):** fuente micrófono → tono de 500 Hz → tono de 2 kHz → barrido de 100 Hz a 7,9 kHz.
- **Potenciómetro:** ganancia del micrófono entre 1 y 20.

Parámetros principales, al inicio del archivo: `FC = 1000` Hz, `FIR_M = 64`, `IIR_N = 8`, `PASA_ALTOS = false`, `FS = 16000`, `NFFT = 512`.

Al arrancar se imprimen los coeficientes, la verificación de fase lineal del FIR, la estabilidad del IIR, el barrido de atenuación y el benchmark FIR vs IIR. Luego, cada 500 ms, se imprimen los niveles de entrada y salida, el pico de frecuencia, la atenuación, el tiempo de FFT y la carga de CPU del filtro.

## Validación en MATLAB

Abrir `MATLAB/Proyecto_DSP_Completo_Final.m` y ejecutarlo. Genera 12 figuras (aliasing, eco, linealidad, FFT, ventanas, STFT, detector de notas, filtros FIR/IIR e integración) e imprime en consola la tabla comparativa FIR vs IIR y los coeficientes.
