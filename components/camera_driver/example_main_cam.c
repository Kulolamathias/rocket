/**
 * @file main/main.c
 * @author Matthithyahu
 * @date 2026/06/02
 * @brief Example: SD card logging + camera capture every 10 seconds.
 */

#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "camera_driver.h"
#include "sd_card.h"      // assuming you have an SD card component

static const char *TAG = "MAIN";

void camera_task(void *pvParams) {
    char filename[64];
    int count = 1;

    // Create /sdcard/photos directory (SD card must be mounted first)
    mkdir("/sdcard/photos", 0755);

    while (1) {
        snprintf(filename, sizeof(filename), "/sdcard/photos/pic_%04d.jpg", count++);
        esp_err_t ret = camera_capture(filename, NULL, NULL);
        if (ret == ESP_OK) {
            ESP_LOGI(TAG, "Captured and saved %s", filename);
        } else {
            ESP_LOGE(TAG, "Capture failed");
        }
        vTaskDelay(pdMS_TO_TICKS(10000)); // every 10 seconds
    }
}

void app_main(void) {
    ESP_LOGI(TAG, "Starting system");

    // Mount SD card (your existing code)
    ESP_ERROR_CHECK(sd_mount());

    // Initialise camera with default settings (PSRAM, 20 MHz, quality 12)
    camera_config_t cfg = {
        .jpeg_quality = 12,
        .fb_count = 2,
        .use_psram = true,
        .verbose = true
    };
    ESP_ERROR_CHECK(camera_init(&cfg));

    // Start camera capture task
    xTaskCreate(camera_task, "camera", 8192, NULL, 5, NULL);
}