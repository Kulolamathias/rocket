/**
 * @file components/camera_driver/include/camera_driver.h
 * @author Matthithyahu
 * @date 2026/06/02
 * @brief Simple camera library for ESP32‑S3 with OV3660/OV2640.
 *
 * Usage:
 *   cam_config_t cfg = CAM_CONFIG_DEFAULT();
 *   camera_init(&cfg);
 *   camera_capture("/sdcard/photo.jpg", NULL, NULL);
 */

#ifndef CAMERA_DRIVER_H
#define CAMERA_DRIVER_H

#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Camera configuration parameters.
 */
typedef struct {
    int xclk_freq_hz;        ///< XCLK frequency (Hz). Default 20 MHz.
    int jpeg_quality;        ///< JPEG quality (0–63, lower = better). Default 12.
    int fb_count;            ///< Number of frame buffers (1 or 2). Default 2.
    bool use_psram;          ///< Use PSRAM if available. Default true.
    bool verbose;            ///< Enable verbose logging. Default false.
} cam_config_t;

/**
 * @brief Returns default configuration.
 */
static inline cam_config_t cam_config_default(void) {
    return (cam_config_t){
        .xclk_freq_hz = 20000000,
        .jpeg_quality = 12,
        .fb_count = 2,
        .use_psram = true,
        .verbose = false
    };
}

/**
 * @brief Initialise camera with given configuration.
 * @param cfg Pointer to configuration (NULL = use defaults).
 * @return ESP_OK on success.
 */
esp_err_t camera_init(const cam_config_t *cfg);

/**
 * @brief Capture a JPEG image and optionally save to file or return buffer.
 * @param save_path If not NULL, saves to this file (e.g. "/sdcard/photo.jpg").
 * @param out_buffer If not NULL, pointer to allocated buffer (caller must free).
 * @param out_len Length of the returned buffer.
 * @return ESP_OK on success.
 */
esp_err_t camera_capture(const char *save_path, uint8_t **out_buffer, size_t *out_len);

/**
 * @brief Get size of last captured frame (bytes).
 */
size_t camera_get_last_frame_size(void);

/**
 * @brief Deinitialise camera.
 */
esp_err_t camera_deinit(void);

#ifdef __cplusplus
}
#endif

#endif /* CAMERA_DRIVER_H */