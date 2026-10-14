#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#include "i2s_mic.h"
#include "i2s_spk.h"

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_err.h"
#include "esp_heap_caps.h"

static const char *TAG = "audio";

#define SAMPLE_RATE 16000
#define REC_SECONDS 5
#define TOTAL_SAMPLES (SAMPLE_RATE * REC_SECONDS)

#define GAIN_SHIFT 14
#define MIC_KEEP_SLOT 0

// Pines micrófono
#define MIC_GPIO_BCK 47
#define MIC_GPIO_WS 45
#define MIC_GPIO_DATA 46

// Pines altavoz
#define SPK_GPIO_BCK 5
#define SPK_GPIO_WS 6
#define SPK_GPIO_DATA 7

#define MIC_FRAMES 240
#define MIC_BUF_BYTES (MIC_FRAMES * 2 * sizeof(int32_t))
static int32_t s_mic_buffer[MIC_FRAMES * 2];

#define SPK_FRAMES 240
#define SPK_BUF_BYTES (SPK_FRAMES * 2 * sizeof(int16_t))
static int16_t s_spk_buffer[SPK_FRAMES * 2];
static uint8_t s_silence[SPK_BUF_BYTES];

// Grabación
static void record(int16_t *buffer, size_t total_frames)
{
  size_t got = 0;
  ESP_ERROR_CHECK(i2s_mic_start());
  ESP_LOGI(TAG, "Grabando %d s...", REC_SECONDS);

  while (got < total_frames)
  {
    size_t read = 0;
    esp_err_t ret = i2s_mic_read(s_mic_buffer, MIC_BUF_BYTES, &read, 1000);

    if (ret == ESP_ERR_TIMEOUT)
      continue;
    if (ret != ESP_OK)
    {
      ESP_LOGW(TAG, "Error al leer del micrófono: %s", esp_err_to_name(ret));
      break;
    }

    size_t frames = read / (2 * sizeof(int32_t));
    for (size_t i = 0; i < frames && got < total_frames; i++)
    {
      int32_t v = s_mic_buffer[i * 2 + MIC_KEEP_SLOT] >> GAIN_SHIFT;
      if (v > INT16_MAX)
        v = INT16_MAX;
      if (v < INT16_MIN)
        v = INT16_MIN;
      buffer[got++] = (int16_t)v;
    }
  }

  ESP_ERROR_CHECK(i2s_mic_stop());
  ESP_LOGI(TAG, "Grabación finalizada (%u muestras, overflows: %lu).",
           (unsigned)got, (unsigned long)i2s_mic_get_overflow_count());
}

static void spk_write_all(const void *data, size_t bytes)
{
  const uint8_t *p = (const uint8_t *)data;
  size_t sent = 0;

  while (sent < bytes)
  {
    size_t n = 0;
    esp_err_t ret = i2s_spk_send_buffer((void *)(p + sent), bytes - sent, &n);
    if (ret != ESP_OK && ret != ESP_ERR_TIMEOUT)
    {
      ESP_LOGW(TAG, "Error al reproducir: %s", esp_err_to_name(ret));
      return;
    }
    sent += n;
    if (n == 0)
      return;
  }
}

// Reproducción
static void play(const int16_t *buffer, size_t total_frames)
{
  size_t pos = 0;

  ESP_ERROR_CHECK(i2s_spk_start());
  ESP_LOGI(TAG, "Reproduciendo...");

  while (pos < total_frames)
  {
    size_t frames = total_frames - pos;
    if (frames > SPK_FRAMES)
      frames = SPK_FRAMES;

    for (size_t i = 0; i < frames; i++)
    {
      s_spk_buffer[i * 2] = buffer[pos + i];
      s_spk_buffer[i * 2 + 1] = buffer[pos + i];
    }

    spk_write_all(s_spk_buffer, frames * 2 * sizeof(int16_t));
    pos += frames;
  }

  for (int i = 0; i < 6; i++)
    spk_write_all(s_silence, SPK_BUF_BYTES);

  ESP_ERROR_CHECK(i2s_spk_stop());
  ESP_LOGI(TAG, "Reproducción finalizada.");
}

void app_main(void)
{
  int16_t *audio = heap_caps_malloc(TOTAL_SAMPLES * sizeof(int16_t),
                                    MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
  if (!audio)
    audio = heap_caps_malloc(TOTAL_SAMPLES * sizeof(int16_t), MALLOC_CAP_8BIT);
  if (!audio)
  {
    ESP_LOGE(TAG, "Error al asignar memoria para el audio.");
    return;
  }

  i2s_mic_config_t mic_cfg = {
      .sample_rate = SAMPLE_RATE,
      .bits_per_sample = 32,
      .channel_count = 2, // estéreo
      .slot_mode = I2S_SLOT_MODE_STEREO,
      .gpio_bck = MIC_GPIO_BCK,
      .gpio_ws = MIC_GPIO_WS,
      .gpio_data = MIC_GPIO_DATA,
      .port = I2S_NUM_0,
      .dma_buffer_count = 6,
      .dma_buffer_size = MIC_BUF_BYTES};

  i2s_spk_config_t spk_cfg = {
      .sample_rate = SAMPLE_RATE,
      .bits_per_sample = 16,
      .channel_count = 2, // estéreo
      .slot_mode = I2S_SLOT_MODE_STEREO,
      .gpio_bck = SPK_GPIO_BCK,
      .gpio_ws = SPK_GPIO_WS,
      .gpio_data = SPK_GPIO_DATA,
      .port = I2S_NUM_1,
      .dma_buffer_count = 6,
      .dma_buffer_size = SPK_BUF_BYTES,
      .write_timeout = portMAX_DELAY,
      .user_ctx = NULL};

  ESP_ERROR_CHECK(i2s_mic_init(&mic_cfg));
  ESP_ERROR_CHECK(i2s_spk_init(&spk_cfg));

  while (1)
  {
    record(audio, TOTAL_SAMPLES);
    play(audio, TOTAL_SAMPLES);
    vTaskDelay(pdMS_TO_TICKS(1000));
  }
}
