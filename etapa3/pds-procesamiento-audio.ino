
#include <Arduino.h>
#include <ESP_I2S.h>
#include <Wire.h>
#include <Adafruit_ADS1X15.h>
#include <math.h>
#include <string.h>

// esp-dsp se usa solo si el core la incluye (deteccion automatica en tiempo de compilacion).
#if defined(__has_include)
  #if __has_include("dsps_fft2r.h")
    #include "dsps_fft2r.h"
    #define USE_ESP_DSP 1
  #else
    #define USE_ESP_DSP 0
  #endif
#else
  #define USE_ESP_DSP 0
#endif

// ---------------- Pines ----------------
#define MIC_SCK   12
#define MIC_WS    11
#define MIC_SD    10
#define AMP_BCLK  17
#define AMP_LRC   16
#define AMP_DIN   15
#define I2C_SDA    8
#define I2C_SCL    9
#define BTN_PIN    4

// ---------------- Configuracion de filtros ----------------
constexpr float FC = 1000.0f;
constexpr bool PASA_ALTOS = false;  // false = pasa-bajos, true = pasa-altos
constexpr int FIR_M = 64;           // orden par; coeficientes = FIR_M + 1
constexpr int IIR_N = 8;             // orden Butterworth par: 2, 4, 6 u 8
constexpr float TONO_PASO = 500.0f;
constexpr float TONO_RECHAZO = 2000.0f;

// ---------------- Parametros de audio ----------------
constexpr uint32_t FS = 16000;
constexpr int BLK = 256;
constexpr int NFFT = 512;
constexpr int MAXT = 257;
constexpr float PI2 = 6.2831853071795864769f;

// Ajustes seguros iniciales. La ganancia del micro la controla el potenciometro.
// GANANCIA_MIN/MAX se aplican solo a la fuente microfono.
constexpr float GANANCIA_MIN = 1.0f;
constexpr float GANANCIA_MAX = 20.0f;
constexpr float GANANCIA_INICIAL = 1.0f;
// Atenuacion digital adicional antes del MAX98357A. Subir gradualmente si hace falta.
constexpr float SALIDA_GAIN = 0.5f;
// Amplitud de los tonos de prueba antes de SALIDA_GAIN.
constexpr float TONO_AMP = 0.35f;

static_assert(FIR_M <= 256, "FIR_M supera MAXT");
static_assert((FIR_M % 2) == 0, "FIR_M debe ser par");
static_assert((IIR_N >= 2) && (IIR_N <= 8) && ((IIR_N % 2) == 0), "IIR_N debe ser par entre 2 y 8");
static_assert(FC > 0.0f && FC < (FS / 2.0f), "FC debe estar entre 0 y Nyquist");
static_assert((NFFT & (NFFT - 1)) == 0, "NFFT debe ser potencia de dos");

I2SClass i2sIn;
I2SClass i2sOut;
Adafruit_ADS1115 ads;
bool adsOk = false;
QueueHandle_t qAn = nullptr;

struct Blk {
  float x[BLK];
  float y[BLK];
};

// ---------------- Estado compartido ----------------
volatile int src = 0;                 // 0 micro, 1 tono paso, 2 tono rechazo, 3 barrido
volatile int proc = 0;                // 0 directo, 1 FIR, 2 IIR
volatile float micGain = GANANCIA_INICIAL;
volatile float msIn = 0.0f;
volatile float msOut = 0.0f;
volatile float procUs = 0.0f;
volatile float fftUs = 0.0f;
volatile float fpsAn = 0.0f;
volatile float pkInHz = 0.0f;
volatile float pkInAmp = 0.0f;
volatile float pkOutHz = 0.0f;
volatile float pkOutAmp = 0.0f;

const char *NOM_PROC[3] = {"DIRECTO", "FIR", "IIR"};
const char *NOM_SRC[4] = {"microfono", "tono banda de paso", "tono banda de rechazo", "barrido 100-7900 Hz"};

// ---------------- FIR por ventanas (sinc * Hamming) ----------------
struct FIRf {
  float h[MAXT] = {};
  float buf[2 * MAXT] = {};
  int L = FIR_M + 1;
  int idx = 0;

  float step(float x) {
    idx = idx ? idx - 1 : L - 1;
    buf[idx] = x;
    buf[idx + L] = x;
    const float *p = buf + idx;
    float a = 0.0f;
    for (int k = 0; k < L; ++k) a += h[k] * p[k];
    return a;
  }

  void reset() {
    memset(buf, 0, sizeof(buf));
    idx = 0;
  }
} firLive;

void firDesign(float *h, int M, float f, bool hp) {
  float sum = 0.0f;
  for (int n = 0; n <= M; ++n) {
    int m = n - M / 2;
    float v;
    if (m == 0) v = 2.0f * f / FS;
    else v = sinf(PI2 * f * m / FS) / (PI2 * 0.5f * m);
    v *= 0.54f - 0.46f * cosf(PI2 * n / M);  // Hamming
    h[n] = v;
    sum += v;
  }
  if (fabsf(sum) < 1.0e-12f) sum = 1.0f;
  for (int n = 0; n <= M; ++n) h[n] /= sum;

  if (hp) {
    for (int n = 0; n <= M; ++n) h[n] = -h[n];
    h[M / 2] += 1.0f;
  }
}

// ---------------- IIR Butterworth en secciones de segundo orden ----------------
struct IIRf {
  int S = IIR_N / 2;
  float c[4][5] = {};       // b0,b1,b2,a1,a2
  float z[4][2] = {};

  float step(float x) {
    for (int s = 0; s < S; ++s) {
      float y = c[s][0] * x + z[s][0];
      z[s][0] = c[s][1] * x - c[s][3] * y + z[s][1];
      z[s][1] = c[s][2] * x - c[s][4] * y;
      x = y;
    }
    return x;
  }

  void reset() { memset(z, 0, sizeof(z)); }
} iirLive;

void iirDesign(float c[][5], int order, float f, bool hp) {
  const float w0 = PI2 * f / FS;
  const float cw = cosf(w0);
  const float sw = sinf(w0);

  for (int k = 1; k <= order / 2; ++k) {
    const float Q = 1.0f / (2.0f * sinf((2.0f * k - 1.0f) * (PI2 / 2.0f) / (2.0f * order)));
    const float alpha = sw / (2.0f * Q);
    const float a0 = 1.0f + alpha;
    float b0, b1, b2;

    if (!hp) {
      b0 = (1.0f - cw) / 2.0f;
      b1 = 1.0f - cw;
      b2 = b0;
    } else {
      b0 = (1.0f + cw) / 2.0f;
      b1 = -(1.0f + cw);
      b2 = b0;
    }

    float *r = c[k - 1];
    r[0] = b0 / a0;
    r[1] = b1 / a0;
    r[2] = b2 / a0;
    r[3] = -2.0f * cw / a0;
    r[4] = (1.0f - alpha) / a0;
  }
}

float polePorBiquad(const float *c) {
  const float a1 = c[3];
  const float a2 = c[4];
  const float d = a1 * a1 - 4.0f * a2;
  if (d < 0.0f) return sqrtf(fmaxf(a2, 0.0f));
  const float s = sqrtf(d);
  return fmaxf(fabsf((-a1 + s) / 2.0f), fabsf((-a1 - s) / 2.0f));
}

// ---------------- FFT radix-2 propia ----------------
// d contiene NFFT pares real/imaginario: [re0,im0,re1,im1,...]
float winH[NFFT];
float sumW = 0.0f;
float fbuf[2 * NFFT] __attribute__((aligned(16)));
float mg[NFFT / 2 + 1];

void fftSW(float *d, int n) {  // respaldo si esp-dsp no esta disponible
  // Permutacion bit-reversal
  for (int i = 1, j = 0; i < n; ++i) {
    int bit = n >> 1;
    for (; j & bit; bit >>= 1) j ^= bit;
    j ^= bit;
    if (i < j) {
      const float tr = d[2 * i];
      const float ti = d[2 * i + 1];
      d[2 * i] = d[2 * j];
      d[2 * i + 1] = d[2 * j + 1];
      d[2 * j] = tr;
      d[2 * j + 1] = ti;
    }
  }

  for (int len = 2; len <= n; len <<= 1) {
    const float ang = -PI2 / len;
    const float wr0 = cosf(ang);
    const float wi0 = sinf(ang);
    for (int i = 0; i < n; i += len) {
      float wr = 1.0f;
      float wi = 0.0f;
      for (int j = 0; j < len / 2; ++j) {
        const int a = 2 * (i + j);
        const int b = 2 * (i + j + len / 2);
        const float vr = d[b] * wr - d[b + 1] * wi;
        const float vi = d[b] * wi + d[b + 1] * wr;
        d[b] = d[a] - vr;
        d[b + 1] = d[a + 1] - vi;
        d[a] += vr;
        d[a + 1] += vi;
        const float t = wr * wr0 - wi * wi0;
        wi = wr * wi0 + wi * wr0;
        wr = t;
      }
    }
  }
}

bool dspOk = false;  // true si esp-dsp esta disponible y se inicializo bien

void fftRun(float *d, int n) {
#if USE_ESP_DSP
  if (dspOk) {
    dsps_fft2r_fc32(d, n);   // FFT radix-2 compleja, optimizada para ESP32-S3
    dsps_bit_rev_fc32(d, n); // deja el resultado en orden natural
    return;
  }
#endif
  fftSW(d, n);
}

void peakOf(const float *ring, volatile float *hz, volatile float *amp) {
  for (int i = 0; i < NFFT; ++i) {
    fbuf[2 * i] = ring[i] * winH[i];
    fbuf[2 * i + 1] = 0.0f;
  }

  fftRun(fbuf, NFFT);
  int kp = 2;
  float mx = 0.0f;

  for (int k = 0; k <= NFFT / 2; ++k) {
    const float re = fbuf[2 * k];
    const float im = fbuf[2 * k + 1];
    mg[k] = 2.0f * sqrtf(re * re + im * im) / fmaxf(sumW, 1.0e-12f);
    if (k >= 2 && k < NFFT / 2 && mg[k] > mx) {
      mx = mg[k];
      kp = k;
    }
  }

  float delta = 0.0f;
  if (kp > 0 && kp < NFFT / 2) {
    const float a = logf(mg[kp - 1] + 1.0e-12f);
    const float b = logf(mg[kp] + 1.0e-12f);
    const float c = logf(mg[kp + 1] + 1.0e-12f);
    const float den = a - 2.0f * b + c;
    if (fabsf(den) > 1.0e-12f) delta = 0.5f * (a - c) / den;
  }

  *hz = (kp + delta) * (float)FS / NFFT;
  *amp = mx;
}

// ---------------- Diagnostico y mediciones de filtros ----------------
void measure(float fr, float &dbF, float &dbI) {
  firLive.reset();
  iirLive.reset();
  double si = 0.0, sf = 0.0, sii = 0.0;
  float ph = 0.0f;
  const float dp = PI2 * fr / FS;

  for (int n = 0; n < 4096; ++n) {
    const float x = sinf(ph);
    ph += dp;
    if (ph >= PI2) ph -= PI2;
    const float yf = firLive.step(x);
    const float yi = iirLive.step(x);
    if (n >= 2048) {
      si += (double)x * x;
      sf += (double)yf * yf;
      sii += (double)yi * yi;
    }
  }

  dbF = 10.0f * log10f((float)(sf / si) + 1.0e-20f);
  dbI = 10.0f * log10f((float)(sii / si) + 1.0e-20f);
  firLive.reset();
  iirLive.reset();
}

void printSpecs() {
  Serial.println();
  Serial.println(F("================ PDS ETAPA 3 - ESP32-S3 ================"));
  Serial.printf("Fs=%lu Hz | bloque=%d muestras (%.1f ms) | FFT=%d (df=%.2f Hz)\n",
                (unsigned long)FS, BLK, 1000.0f * BLK / FS, NFFT, (float)FS / NFFT);
  Serial.printf("Filtro %s | fc=%.1f Hz\n", PASA_ALTOS ? "pasa-altos" : "pasa-bajos", FC);
  Serial.printf("FIR Hamming: orden=%d, coeficientes=%d, retardo=%d muestras (%.2f ms)\n",
                FIR_M, FIR_M + 1, FIR_M / 2, 1000.0f * (FIR_M / 2) / FS);
  Serial.printf("IIR Butterworth: orden=%d, secciones SOS=%d\n", IIR_N, IIR_N / 2);
  Serial.printf("Ganancia micro inicial=%.2f (rango %.2f..%.2f), salida digital=%.2f\n",
                (float)micGain, GANANCIA_MIN, GANANCIA_MAX, SALIDA_GAIN);
  Serial.printf("FFT de %d puntos con %s\n", NFFT,
                dspOk ? "esp-dsp (dsps_fft2r_fc32)" : "implementacion propia radix-2 (esp-dsp no disponible)");
  Serial.println(F("--------------------------------------------------------"));
}

void printFilters() {
  Serial.printf("#FIR,Fs=%lu,M=%d,fc=%.1f,hp=%d\n", (unsigned long)FS, FIR_M, FC, (int)PASA_ALTOS);
  for (int k = 0; k <= FIR_M; ++k) Serial.printf("FIR,%d,%.9f\n", k, firLive.h[k]);

  Serial.printf("#IIR,Fs=%lu,orden=%d,fc=%.1f,hp=%d\n", (unsigned long)FS, IIR_N, FC, (int)PASA_ALTOS);
  for (int s = 0; s < iirLive.S; ++s) {
    Serial.printf("SOS,%.9f,%.9f,%.9f,1,%.9f,%.9f\n",
                  iirLive.c[s][0], iirLive.c[s][1], iirLive.c[s][2],
                  iirLive.c[s][3], iirLive.c[s][4]);
  }

  bool sim = true;
  for (int k = 0; k <= FIR_M; ++k) {
    if (fabsf(firLive.h[k] - firLive.h[FIR_M - k]) > 1.0e-6f) sim = false;
  }

  float pmax = 0.0f;
  for (int s = 0; s < iirLive.S; ++s) pmax = fmaxf(pmax, polePorBiquad(iirLive.c[s]));

  Serial.printf("FIR: coeficientes simetricos (fase lineal): %s\n", sim ? "SI" : "NO");
  Serial.printf("IIR: modulo maximo de polos=%.6f -> %s\n", pmax, pmax < 1.0f ? "ESTABLE" : "INESTABLE");
}

void printSweep() {
  Serial.println(F("--- BARRIDO DE ATENUACION MEDIDA EN EL ESP32 ---"));
  Serial.println(F("SWEEP,Hz,FIR_dB,IIR_dB"));
  for (int i = 0; i < 40; ++i) {
    const float fr = 100.0f * powf(75.0f, i / 39.0f);  // 100 Hz a 7.5 kHz
    float a, b;
    measure(fr, a, b);
    Serial.printf("SWEEP,%.1f,%.2f,%.2f\n", fr, a, b);
  }

  float a1, b1, a2, b2;
  measure(TONO_PASO, a1, b1);
  measure(TONO_RECHAZO, a2, b2);
  Serial.printf("Banda de paso %.0f Hz: FIR %.2f dB | IIR %.2f dB\n", TONO_PASO, a1, b1);
  Serial.printf("Banda de rechazo %.0f Hz: FIR %.2f dB | IIR %.2f dB\n", TONO_RECHAZO, a2, b2);
}

void printBench() {
  static float x[BLK];
  static float y[BLK];
  for (int i = 0; i < BLK; ++i) x[i] = 0.3f * sinf(PI2 * 440.0f * i / FS);

  const int R = 20;
  uint32_t t = micros();
  for (int r = 0; r < R; ++r) {
    for (int i = 0; i < BLK; ++i) y[i] = firLive.step(x[i]);
  }
  const float tf = (float)(micros() - t) / R;

  t = micros();
  for (int r = 0; r < R; ++r) {
    for (int i = 0; i < BLK; ++i) y[i] = iirLive.step(x[i]);
  }
  const float ti = (float)(micros() - t) / R;

  firLive.reset();
  iirLive.reset();
  const float budget = 1.0e6f * BLK / FS;

  Serial.println(F("--- BENCHMARK FIR vs IIR ---"));
  Serial.printf("Presupuesto por bloque=%.1f us\n", budget);
  Serial.printf("FIR: orden=%d, %d coeficientes, %.1f us/bloque (%.2f%%)\n",
                FIR_M, FIR_M + 1, tf, 100.0f * tf / budget);
  Serial.printf("IIR: orden=%d, %d coeficientes SOS, %.1f us/bloque (%.2f%%)\n",
                IIR_N, 5 * (IIR_N / 2), ti, 100.0f * ti / budget);
}

// ---------------- Tarea de audio ----------------
void audioTask(void *arg) {
  (void)arg;
  static int32_t raw[BLK];
  static Blk B;
  static int16_t stereo[2 * BLK];

  float dcx = 0.0f;
  float dcy = 0.0f;
  float phase = 0.0f;
  float chirpHz = 100.0f;

  for (;;) {
    const size_t wantBytes = sizeof(raw);
    const size_t gotBytes = i2sIn.readBytes((char *)raw, wantBytes);
    if (gotBytes != wantBytes) {
      // No reutilizar muestras antiguas ni enviar bloques incompletos.
      vTaskDelay(1);
      continue;
    }

    const float gMic = micGain;
    for (int i = 0; i < BLK; ++i) {
      // INMP441: muestra de 24 bits alineada a la izquierda en slot de 32 bits.
      const float v = (float)raw[i] / 2147483648.0f;
      // Pasa-altos DC de primer orden para eliminar componente continua.
      dcy = v - dcx + 0.995f * dcy;
      dcx = v;
      B.x[i] = dcy * gMic;
    }

    const int selectedSrc = src;
    if (selectedSrc == 1 || selectedSrc == 2) {
      const float f = (selectedSrc == 1) ? TONO_PASO : TONO_RECHAZO;
      const float dp = PI2 * f / FS;
      for (int i = 0; i < BLK; ++i) {
        B.x[i] = TONO_AMP * sinf(phase);
        phase += dp;
        if (phase >= PI2) phase -= PI2;
      }
    } else if (selectedSrc == 3) {
      for (int i = 0; i < BLK; ++i) {
        B.x[i] = TONO_AMP * sinf(phase);
        phase += PI2 * chirpHz / FS;
        if (phase >= PI2) phase -= PI2;
        chirpHz += 7800.0f / (5.0f * FS);
        if (chirpHz > 7900.0f) chirpHz = 100.0f;
      }
    }

    const uint32_t t0 = micros();
    switch (proc) {
      case 1:
        for (int i = 0; i < BLK; ++i) B.y[i] = firLive.step(B.x[i]);
        break;
      case 2:
        for (int i = 0; i < BLK; ++i) B.y[i] = iirLive.step(B.x[i]);
        break;
      default:
        memcpy(B.y, B.x, sizeof(B.x));
        break;
    }
    const uint32_t elapsed = micros() - t0;
    procUs += 0.05f * ((float)elapsed - procUs);

    float pin = 0.0f;
    float pout = 0.0f;
    for (int i = 0; i < BLK; ++i) {
      pin += B.x[i] * B.x[i];
      pout += B.y[i] * B.y[i];

      // Atenuacion global para arrancar con un nivel de salida prudente.
      float sample = B.y[i] * SALIDA_GAIN;
      if (sample > 0.95f) sample = 0.95f;
      if (sample < -0.95f) sample = -0.95f;
      const int16_t s = (int16_t)lrintf(sample * 32767.0f);
      stereo[2 * i] = s;
      stereo[2 * i + 1] = s;
    }

    msIn += 0.2f * (pin / BLK - msIn);
    msOut += 0.2f * (pout / BLK - msOut);

    const size_t written = i2sOut.write((const uint8_t *)stereo, sizeof(stereo));
    if (written != sizeof(stereo)) {
      // No imprimir por cada fallo: el monitor serie podria saturarse.
      static uint32_t lastWarn = 0;
      if (millis() - lastWarn > 2000) {
        lastWarn = millis();
        Serial.printf("[ERROR] I2S TX escribio %u de %u bytes\n",
                      (unsigned)written, (unsigned)sizeof(stereo));
      }
    }

    // La cola puede llenarse si el analisis no alcanza a procesar; no bloquear audio.
    if (qAn != nullptr) xQueueSend(qAn, &B, 0);
  }
}

// ---------------- Tarea de analisis ----------------
void analysisTask(void *arg) {
  (void)arg;
  static Blk B;
  static float ringIn[NFFT] = {};
  static float ringOut[NFFT] = {};
  uint32_t cnt = 0;
  uint32_t frames = 0;
  uint32_t tSec = millis();

  for (;;) {
    if (xQueueReceive(qAn, &B, portMAX_DELAY) != pdTRUE) continue;

    memmove(ringIn, ringIn + BLK, (NFFT - BLK) * sizeof(float));
    memmove(ringOut, ringOut + BLK, (NFFT - BLK) * sizeof(float));
    memcpy(ringIn + NFFT - BLK, B.x, sizeof(B.x));
    memcpy(ringOut + NFFT - BLK, B.y, sizeof(B.y));

    if ((++cnt % 2) != 0) continue;

    const uint32_t t0 = micros();
    peakOf(ringIn, &pkInHz, &pkInAmp);
    const uint32_t t1 = micros();
    peakOf(ringOut, &pkOutHz, &pkOutAmp);
    // Tiempo de UNA FFT de NFFT puntos (ventana + FFT + modulo + pico).
    fftUs += 0.1f * ((float)(t1 - t0) - fftUs);

    ++frames;
    const uint32_t now = millis();
    if (now - tSec >= 1000) {
      fpsAn = frames * 1000.0f / (float)(now - tSec);
      frames = 0;
      tSec = now;
    }
  }
}

// ---------------- Controles ----------------
void potUpdate() {
  if (!adsOk) return;

  static float smoothed = 0.0f;
  static bool first = true;
  static uint32_t lastDebug = 0;

  const int16_t adc = ads.readADC_SingleEnded(0);
  // GAIN_ONE = +/-4.096 V; a 3.3 V corresponden aprox. 26400 cuentas.
  const float position = constrain((float)adc / 26400.0f, 0.0f, 1.0f);

  if (first) {
    smoothed = position;
    first = false;
  }
  smoothed += 0.20f * (position - smoothed);

  micGain = GANANCIA_MIN + smoothed * (GANANCIA_MAX - GANANCIA_MIN);

  if (millis() - lastDebug >= 1000) {
    lastDebug = millis();
    Serial.printf("[POT] ADC=%d | posicion=%.3f | ganancia_micro=%.2f\n",
                  adc, position, (float)micGain);
  }
}

void buttonUpdate() {
  static bool lastReading = HIGH;
  static bool stableState = HIGH;
  static uint32_t lastChange = 0;
  static uint32_t pressedAt = 0;

  const bool reading = digitalRead(BTN_PIN);
  const uint32_t now = millis();

  if (reading != lastReading) {
    lastReading = reading;
    lastChange = now;
  }

  if ((now - lastChange) >= 30 && reading != stableState) {
    stableState = reading;
    if (stableState == LOW) {
      pressedAt = now;
    } else {
      const uint32_t duration = now - pressedAt;
      if (duration >= 800) {
        src = (src + 1) % 4;
        Serial.printf("\n>>> FUENTE = %s\n", NOM_SRC[src]);
      } else {
        proc = (proc + 1) % 3;
        Serial.printf("\n>>> FILTRO = %s\n", NOM_PROC[proc]);
      }
    }
  }
}

void printStatus() {
  const float inDb = 10.0f * log10f((float)msIn + 1.0e-12f) + 3.0103f;
  // Nivel justo a la salida del filtro, sin SALIDA_GAIN, para que inDb - outDb sea la atenuacion real.
  const float outDb = 10.0f * log10f((float)msOut + 1.0e-12f) + 3.0103f;
  char pi[16];
  char po[16];

  if (pkInAmp > 0.003f) snprintf(pi, sizeof(pi), "%5.0f Hz", (float)pkInHz);
  else snprintf(pi, sizeof(pi), "  --   ");
  if (pkOutAmp > 0.003f) snprintf(po, sizeof(po), "%5.0f Hz", (float)pkOutHz);
  else snprintf(po, sizeof(po), "  --   ");

  const float budget = 1.0e6f * BLK / FS;
  Serial.printf("[%s] fuente=%-21s gan.mic=%4.2f | ENT %6.1f dB pico %s | SAL %6.1f dB pico %s | atenuacion %5.1f dB | FFT %4.0f us %2.0f cuad/s | filtro %4.0f us/bloque (%2.1f%% CPU)\n",
                NOM_PROC[proc], NOM_SRC[src], (float)micGain,
                inDb, pi, outDb, po, inDb - outDb,
                (float)fftUs, (float)fpsAn,
                (float)procUs, 100.0f * (float)procUs / budget);
}

// ---------------- setup / loop ----------------
void setup() {
  Serial.begin(115200);
  delay(500);
  const uint32_t serialStart = millis();
  while (!Serial && (millis() - serialStart < 2500)) delay(10);

  Serial.println();
  Serial.println(F("[BOOT] Proyecto PDS Etapa 3 - ESP32-S3"));
  Serial.println(F("[BOOT] Serial activo a 115200 baudios"));
  Serial.flush();

  pinMode(BTN_PIN, INPUT_PULLUP);

  // ADS1115
  Wire.begin(I2C_SDA, I2C_SCL);
  Wire.setClock(400000);
  adsOk = ads.begin(0x48, &Wire);
  if (adsOk) {
    ads.setGain(GAIN_ONE);
    ads.setDataRate(RATE_ADS1115_860SPS);
    Serial.println(F("[OK] ADS1115 encontrado en 0x48; potenciometro en A0."));
  } else {
    micGain = GANANCIA_INICIAL;
    Serial.println(F("[AVISO] ADS1115 NO encontrado; se usa ganancia fija inicial."));
  }

  // Diseno de filtros y ventana FFT
  firDesign(firLive.h, FIR_M, FC, PASA_ALTOS);
  iirDesign(iirLive.c, IIR_N, FC, PASA_ALTOS);
  for (int i = 0; i < NFFT; ++i) {
    winH[i] = 0.5f - 0.5f * cosf(PI2 * i / (NFFT - 1));  // Hann
    sumW += winH[i];
  }

#if USE_ESP_DSP
  // Tabla de twiddles de esp-dsp para NFFT puntos. Si falla, se usa la FFT propia.
  dspOk = (dsps_fft2r_init_fc32(NULL, NFFT) == ESP_OK);
#endif

  // Iniciar I2S de entrada
  Serial.println(F("[BOOT] Iniciando I2S del INMP441..."));
  i2sIn.setPins(MIC_SCK, MIC_WS, -1, MIC_SD, -1);
  if (!i2sIn.begin(I2S_MODE_STD, FS, I2S_DATA_BIT_WIDTH_32BIT,
                   I2S_SLOT_MODE_MONO, I2S_STD_SLOT_LEFT)) {
    Serial.println(F("[FATAL] No se pudo iniciar I2S RX. Revisar core, pines y cableado."));
    Serial.flush();
    while (true) delay(1000);
  }
  Serial.println(F("[OK] I2S RX iniciado: 16 kHz, 32 bits, slot izquierdo."));

  // Iniciar I2S de salida
  Serial.println(F("[BOOT] Iniciando I2S del MAX98357A..."));
  i2sOut.setPins(AMP_BCLK, AMP_LRC, AMP_DIN, -1, -1);
  if (!i2sOut.begin(I2S_MODE_STD, FS, I2S_DATA_BIT_WIDTH_16BIT,
                    I2S_SLOT_MODE_STEREO, I2S_STD_SLOT_BOTH)) {
    Serial.println(F("[FATAL] No se pudo iniciar I2S TX. Revisar pines/cableado."));
    Serial.flush();
    while (true) delay(1000);
  }
  Serial.println(F("[OK] I2S TX iniciado: 16 kHz, 16 bits, estereo."));

  printSpecs();
  printFilters();
  Serial.flush();
  printSweep();
  printBench();
  Serial.flush();

  qAn = xQueueCreate(4, sizeof(Blk));
  if (qAn == nullptr) {
    Serial.println(F("[FATAL] No hay memoria para crear la cola de analisis."));
    Serial.flush();
    while (true) delay(1000);
  }

  BaseType_t audioCreated = xTaskCreatePinnedToCore(audioTask, "audio", 8192, nullptr, 5, nullptr, 1);
  BaseType_t analysisCreated = xTaskCreatePinnedToCore(analysisTask, "analisis", 8192, nullptr, 2, nullptr, 0);

  if (audioCreated != pdPASS || analysisCreated != pdPASS) {
    Serial.println(F("[FATAL] No se pudieron crear las tareas FreeRTOS."));
    Serial.flush();
    while (true) delay(1000);
  }

  Serial.println();
  Serial.println(F("[OK] SISTEMA EN MARCHA"));
  Serial.println(F("Boton corto: DIRECTO -> FIR -> IIR"));
  Serial.println(F("Boton largo (>0.8 s): microfono -> tono paso -> tono rechazo -> barrido"));
  Serial.println(F("La ganancia inicial y la salida estan atenuadas por seguridad."));
  Serial.flush();
}

void loop() {
  static uint32_t tPot = 0;
  static uint32_t tStatus = 0;
  const uint32_t now = millis();

  buttonUpdate();

  if (now - tPot >= 100) {
    tPot = now;
    potUpdate();
  }

  if (now - tStatus >= 500) {
    tStatus = now;
    printStatus();
  }

  delay(2);
}
