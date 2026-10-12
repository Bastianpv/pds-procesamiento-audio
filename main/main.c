#include <stdio.h>

#include <esp_log.h>
#include <freertos/FreeRTOS.h>

#include "inmp441.h"

void app_main(void)
{
  uint16_t buffer_size = 512;
  uint16_t sample_rate = 16000;

  inmp441_init();

  int32_t *buffer = (int32_t *)malloc(buffer_size * sizeof(int32_t));

  while (1)
  {
    esp_err_t err = inmp441_read_samples(buffer);

    if (err != ESP_OK)
    {
      ESP_LOGE("APP", "failed to read samples: %s", esp_err_to_name(err));
      continue;
    }

    printf("first sample: %" PRId32 "\n", buffer[0]);
  }
}
