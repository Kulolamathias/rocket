/**
 * @file components/data_logger/data_logger.c
 * @author Matthithyahu
 * @date 2026/05/31
 * @brief Implementation of CSV data logging to SD card.
 */

#include <stdio.h>
#include <sys/stat.h>
#include "esp_log.h"
#include "esp_timer.h"
#include "data_logger.h"
#include "sd_card.h"
#include "app_config.h"

static const char *TAG = "DATA_LOGGER";

esp_err_t log_write_csv_header(void)
{
    if (!sd_is_mounted()) {
        return ESP_ERR_NOT_FOUND;
    }

    /* Check if file exists and is empty */
    struct stat st;
    if (stat(DATA_LOG_PATH, &st) == 0 && st.st_size > 0) {
        /* File already has content – assume header already present */
        return ESP_OK;
    }

    const char *header = "timestamp_ms,temperature_c,free_heap_bytes";
    return sd_write_line(DATA_LOG_PATH, header);
}

esp_err_t log_sensor_data(float temperature, uint32_t free_heap)
{
    if (!sd_is_mounted()) {
        return ESP_ERR_NOT_FOUND;
    }

    int64_t timestamp = esp_timer_get_time() / 1000;  /* milliseconds since boot */
    char line[128];
    snprintf(line, sizeof(line), "%lld,%.2f,%lu", (long long)timestamp, temperature, (unsigned long)free_heap);
    return sd_write_line(DATA_LOG_PATH, line);
}