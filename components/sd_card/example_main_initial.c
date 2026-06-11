/**
 * @file main/main.c
 * @author Matthithyahu
 * @date 2026/05/31
 * @brief Main entry point – initialises SD card and starts data logging task.
 */

#include <stdio.h>
#include <sys/stat.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_err.h"
#include "app_config.h"
#include "sd_card.h"
#include "data_logger.h"

static const char *TAG = "MAIN";

/**
 * @brief Task that periodically logs simulated sensor data.
 *
 * @param pvParams Unused.
 */
static void logging_task(void *pvParams)
{
    TickType_t last_wake_time = xTaskGetTickCount();
    uint32_t counter = 0;

    while (1) {
        /* Simulate temperature (25 + sin(period)) and free heap */
        float temperature = 25.0 + (counter % 10) * 0.5;
        uint32_t free_heap = esp_get_free_heap_size();

        esp_err_t ret = log_sensor_data(temperature, free_heap);
        if (ret != ESP_OK) {
            ESP_LOGE(TAG, "Failed to log data: %s", esp_err_to_name(ret));
        } else {
            ESP_LOGI(TAG, "Logged: temp=%.1f, heap=%lu", temperature, free_heap);
        }

        counter++;
        vTaskDelayUntil(&last_wake_time, pdMS_TO_TICKS(LOG_INTERVAL_MS));
    }
}

void app_main(void)
{
    ESP_LOGI(TAG, "Starting ESP32S3-CAM SD Logger");

    /* Mount SD card */
    esp_err_t ret = sd_mount();
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "SD card mount failed! Error: %s", esp_err_to_name(ret));
        return;
    }
    ESP_LOGI(TAG, "SD card mounted at %s", SD_MOUNT_POINT);

    /* Create directory for data logs (if not exists) */
    char dir_path[64];
    snprintf(dir_path, sizeof(dir_path), "%s/data", SD_MOUNT_POINT);
    mkdir(dir_path, 0755);   /* Ignore errors if already exists */

    /* Write a header to the CSV file (first run only) */
    log_write_csv_header();

    /* Create and start logging task */
    xTaskCreate(logging_task, "data_logger", 4096, NULL, 5, NULL);
}