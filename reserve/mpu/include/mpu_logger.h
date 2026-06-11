#ifndef MPU_LOGGER_H
#define MPU_LOGGER_H

#include "esp_err.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

// Configuration – change as needed
#define MPU_SAMPLE_RATE_HZ     50      // Hz (max 1000, but SD card limits)
#define MPU_LOG_RATE_HZ        1       // How often to flush to SD (Hz)
#define MPU_BUFFER_SIZE        512     // Must be > (SAMPLE_RATE/LOG_RATE)*2

// Start the MPU logger (requires SD mutex from loadcell)
esp_err_t mpu_logger_start(SemaphoreHandle_t sd_mutex);

#endif