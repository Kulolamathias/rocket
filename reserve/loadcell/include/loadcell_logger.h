#ifndef LOADCELL_LOGGER_H
#define LOADCELL_LOGGER_H

#include <stdint.h>
#include "esp_err.h"

// Configuration – adjust as needed
#define LOADCELL_SAMPLE_RATE_HZ     80      // 10 Hz max for most HX711 modules
#define LOADCELL_LOG_RATE_HZ        LOADCELL_SAMPLE_RATE_HZ       // Write to SD every second
#define LOADCELL_BUFFER_SIZE        512     // Must be large enough (sample_rate / log_rate)

/* Pre‑determined scale factor (from calibration with galaxy s22-ultra 228g = 2.2367 N) */
#define LOADCELL_SCALE_N_PER_COUNT  0.000095f

// Initialise the load cell task and logger task
esp_err_t loadcell_logger_start(void);

// Get pointer to the SD card mutex (for camera task)
void* loadcell_get_sd_mutex(void);

#endif