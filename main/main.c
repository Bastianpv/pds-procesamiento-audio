#include <stdint.h>
#include <string.h>

#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "i2s_mic.h"
#include "i2s_spk.h"

static const char *TAG = "audio";

#define SAMPLE_RATE 16000
#define BUFFER_FRAMES 160

// Micrófono
#define MIC_GPIO_BCK 47
#define MIC_GPIO_WS 45
#define MIC_GPIO_DATA 46

#define MIC_BITS_PER_SAMPLE 32
#define MIC_CHANNEL_COUNT 2
#define MIC_DMA_BUFFER_COUNT 3
#define MIC_DMA_BUFFER_BYTES (BUFFER_FRAMES * MIC_CHANNEL_COUNT * (MIC_BITS_PER_SAMPLE / 8))

static int32_t s_mic_buffer[BUFFER_FRAMES * MIC_CHANNEL_COUNT];

// Altavoz
#define SPK_GPIO_BCK 5
#define SPK_GPIO_WS 6
#define SPK_GPIO_DATA 7

#define SPK_BITS_PER_SAMPLE 16
#define SPK_CHANNEL_COUNT 2
#define SPK_DMA_BUFFER_COUNT 3
#define SPK_DMA_BUFFER_SIZE (BUFFER_FRAMES * SPK_CHANNEL_COUNT * 2)

static int16_t s_spk_buffer[BUFFER_FRAMES * SPK_CHANNEL_COUNT];

static size_t convert_for_speaker(const int32_t *mic, size_t mic_bytes, int16_t *spk)
{
  size_t frames = mic_bytes / (MIC_CHANNEL_COUNT * sizeof(int32_t));
  for (size_t i = 0; i < frames; i++)
  {
    int16_t s = (int16_t)(mic[MIC_CHANNEL_COUNT * i] >> 16);
    spk[2 * i] = s;
    spk[2 * i + 1] = s;
  }
  return frames * SPK_CHANNEL_COUNT * (SPK_BITS_PER_SAMPLE / 8);
}

// Task para grabar y reproducir audio
static void record_play(void *arg)
{
  (void)arg;

  while (1)
  {
    size_t bytes_read = 0;
    esp_err_t ret = i2s_mic_read(s_mic_buffer, MIC_DMA_BUFFER_BYTES, &bytes_read, portMAX_DELAY);
    if (ret != ESP_OK)
    {
      ESP_LOGE(TAG, "Error leyendo micrófono: %s", esp_err_to_name(ret));
      vTaskDelay(pdMS_TO_TICKS(100));
      continue;
    }

    size_t out_len = convert_for_speaker(s_mic_buffer, bytes_read, s_spk_buffer);
    uint8_t *out = (uint8_t *)s_spk_buffer;

    size_t sent = 0;
    while (sent < out_len)
    {
      size_t this_sent = 0;
      ret = i2s_spk_send_buffer(out + sent, out_len - sent, &this_sent);
      if (ret != ESP_OK && ret != ESP_ERR_TIMEOUT)
      {
        ESP_LOGE(TAG, "Error enviando a altavoz: %s", esp_err_to_name(ret));
        break;
      }
      sent += this_sent;
      if (this_sent == 0)
        break;
    }
  }
}

// main
void app_main(void)
{
  i2s_mic_config_t mic_cfg = {
      .sample_rate = SAMPLE_RATE,
      .bits_per_sample = MIC_BITS_PER_SAMPLE,
      .channel_count = MIC_CHANNEL_COUNT,
      .slot_mode = I2S_SLOT_MODE_STEREO,
      .gpio_bck = MIC_GPIO_BCK,
      .gpio_ws = MIC_GPIO_WS,
      .gpio_data = MIC_GPIO_DATA,
      .port = I2S_NUM_0,
      .dma_buffer_count = MIC_DMA_BUFFER_COUNT,
      .dma_buffer_size = MIC_DMA_BUFFER_BYTES};

  i2s_spk_config_t spk_cfg = {
      .sample_rate = SAMPLE_RATE,
      .bits_per_sample = SPK_BITS_PER_SAMPLE,
      .channel_count = SPK_CHANNEL_COUNT,
      .slot_mode = I2S_SLOT_MODE_STEREO,
      .gpio_bck = SPK_GPIO_BCK,
      .gpio_ws = SPK_GPIO_WS,
      .gpio_data = SPK_GPIO_DATA,
      .port = I2S_NUM_1,
      .dma_buffer_count = SPK_DMA_BUFFER_COUNT,
      .dma_buffer_size = SPK_DMA_BUFFER_SIZE,
      .write_timeout_ms = portMAX_DELAY,
      .user_ctx = NULL};

  ESP_ERROR_CHECK(i2s_mic_init(&mic_cfg));
  ESP_ERROR_CHECK(i2s_spk_init(&spk_cfg));

  ESP_ERROR_CHECK(i2s_mic_start());
  ESP_ERROR_CHECK(i2s_spk_start());

  xTaskCreate(record_play, TAG, 4096, NULL, 5, NULL);
  vTaskDelete(NULL);
}
