/**
 * @file components/data_logger/include/data_logger.h
 * @author Matthithyahu
 * @date 2026/05/31
 * @brief Data logging utilities – timestamped sensor data to CSV.
 */

#ifndef DATA_LOGGER_H
#define DATA_LOGGER_H

#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Write CSV header to the log file (if file is empty).
 *
 * Creates file "/sdcard/data/sensors.csv" and writes column names.
 * Does nothing if the file already contains data.
 *
 * @return
 *     - ESP_OK on success
 *     - ESP_ERR_NOT_FOUND if SD card not mounted
 *     - ESP_FAIL on file write error
 */
esp_err_t log_write_csv_header(void);

/**
 * @brief Log a single sensor reading with timestamp.
 *
 * Appends a new line to the CSV file: "timestamp_ms, temperature_C, free_heap_bytes"
 *
 * @param temperature Sensor temperature in degrees Celsius.
 * @param free_heap Free heap memory in bytes.
 * @return
 *     - ESP_OK on success
 *     - ESP_ERR_NOT_FOUND if SD card not mounted
 *     - ESP_FAIL on file write error
 */
esp_err_t log_sensor_data(float temperature, uint32_t free_heap);

#ifdef __cplusplus
}
#endif

#endif /* DATA_LOGGER_H */