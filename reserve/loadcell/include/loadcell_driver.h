/**
 * @file loadcell_driver.h
 * @brief Simple HX711 load cell driver – blocking, no external dependencies.
 */

#ifndef LOADCELL_DRIVER_H
#define LOADCELL_DRIVER_H

#include "esp_err.h"
#include "driver/gpio.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Initialise the HX711 pins.
 *
 * Sets SCK as output (low), DOUT as input with pull‑up.
 *
 * @return ESP_OK on success.
 */
esp_err_t loadcell_init(void);

/**
 * @brief Perform zero (tare) calibration.
 *
 * Takes 10 readings, averages them, and stores the offset internally.
 * Assumes no load on the cell.
 *
 * @return ESP_OK if calibration succeeded.
 */
esp_err_t loadcell_tare(void);

/**
 * @brief Set the scale factor (Newtons per raw count).
 *
 * @param scale_n_per_count Calibration value.
 */
void loadcell_set_scale(float scale_n_per_count);

/**
 * @brief Read the current force in Newtons (blocking).
 *
 * Waits for DOUT to go low (data ready), then clocks out 24 bits.
 * Applies offset and scale.
 *
 * @param[out] force_n Pointer to store force in Newtons.
 * @return ESP_OK on success, ESP_ERR_TIMEOUT if no data ready within 100 ms.
 */
esp_err_t loadcell_read_force(float *force_n);

/**
 * @brief Get the raw 24‑bit value (signed) without offset/scale.
 *
 * Useful for debugging.
 *
 * @param[out] raw_raw Pointer to store raw value.
 * @return ESP_OK on success.
 */
esp_err_t loadcell_read_raw(int32_t *raw_val);


#ifdef __cplusplus
}
#endif

#endif /* LOADCELL_DRIVER_H */