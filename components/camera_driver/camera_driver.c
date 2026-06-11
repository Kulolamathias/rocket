/**
 * @file components/camera_driver/camera_driver.c
 * @author Matthithyahu
 * @date 2026/06/02
 * @brief Implementation of the camera library using esp_camera.
 */

#include <stdio.h>
#include <string.h>
#include "esp_log.h"
#include "esp_camera.h"
#include "esp_psram.h"
#include "camera_driver.h"

static const char *TAG = "CAM_DRV";
static bool s_initialized = false;
static size_t s_last_frame_size = 0;

/* ----- Pin mapping for OV3660 (working board) ----- */
#define PIN_PWDN   GPIO_NUM_NC
#define PIN_RESET  GPIO_NUM_NC
#define PIN_XCLK   GPIO_NUM_15
#define PIN_SIOD   GPIO_NUM_4
#define PIN_SIOC   GPIO_NUM_5
#define PIN_D7     GPIO_NUM_16
#define PIN_D6     GPIO_NUM_17
#define PIN_D5     GPIO_NUM_18
#define PIN_D4     GPIO_NUM_12
#define PIN_D3     GPIO_NUM_10
#define PIN_D2     GPIO_NUM_8
#define PIN_D1     GPIO_NUM_9
#define PIN_D0     GPIO_NUM_11
#define PIN_VSYNC  GPIO_NUM_6
#define PIN_HREF   GPIO_NUM_7
#define PIN_PCLK   GPIO_NUM_13

/* ----- Sensor configuration for OV3660 ----- */
static void configure_ov3660(sensor_t *s, int quality) {
    s->set_framesize(s, FRAMESIZE_UXGA);
    s->set_quality(s, quality);
    s->set_brightness(s, 0);
    s->set_contrast(s, 0);
    s->set_saturation(s, 0);
    s->set_special_effect(s, 0);
    s->set_whitebal(s, 1);
    s->set_awb_gain(s, 1);
    s->set_wb_mode(s, 0);
    s->set_exposure_ctrl(s, 1);
    s->set_aec2(s, 0);
    s->set_ae_level(s, 0);
    s->set_aec_value(s, 300);
    s->set_gain_ctrl(s, 1);
    s->set_agc_gain(s, 0);
    s->set_gainceiling(s, GAINCEILING_2X);
    s->set_bpc(s, 0);
    s->set_wpc(s, 1);
    s->set_raw_gma(s, 1);
    s->set_dcw(s, 1);
    s->set_colorbar(s, 0);
}

/* ----- Public API ----- */
esp_err_t camera_init(const cam_config_t *cfg) {
    if (s_initialized) {
        ESP_LOGW(TAG, "Camera already initialised");
        return ESP_OK;
    }

    cam_config_t default_cfg = cam_config_default();
    if (cfg == NULL) cfg = &default_cfg;

    if (cfg->verbose) {
        ESP_LOGI(TAG, "Init: XCLK=%d, quality=%d, fb_count=%d, PSRAM=%s",
                 cfg->xclk_freq_hz, cfg->jpeg_quality, cfg->fb_count,
                 cfg->use_psram ? "yes" : "no");
    }

    // Prepare the esp_camera configuration struct
    camera_config_t esp_cfg = {
        .pin_pwdn  = PIN_PWDN,
        .pin_reset = PIN_RESET,
        .pin_xclk  = PIN_XCLK,
        .pin_sccb_sda = PIN_SIOD,
        .pin_sccb_scl = PIN_SIOC,
        .pin_d7 = PIN_D7,
        .pin_d6 = PIN_D6,
        .pin_d5 = PIN_D5,
        .pin_d4 = PIN_D4,
        .pin_d3 = PIN_D3,
        .pin_d2 = PIN_D2,
        .pin_d1 = PIN_D1,
        .pin_d0 = PIN_D0,
        .pin_vsync = PIN_VSYNC,
        .pin_href  = PIN_HREF,
        .pin_pclk  = PIN_PCLK,
        .xclk_freq_hz = cfg->xclk_freq_hz,
        .ledc_timer = LEDC_TIMER_0,
        .ledc_channel = LEDC_CHANNEL_0,
        .pixel_format = PIXFORMAT_JPEG,
        .frame_size = FRAMESIZE_UXGA,
        .jpeg_quality = cfg->jpeg_quality,
        .fb_count = cfg->fb_count,
        .grab_mode = CAMERA_GRAB_WHEN_EMPTY,
    };

    // Determine frame buffer location
    if (cfg->use_psram && esp_psram_is_initialized()) {
        esp_cfg.fb_location = CAMERA_FB_IN_PSRAM;
        if (cfg->verbose) ESP_LOGI(TAG, "Using PSRAM");
    } else {
        esp_cfg.fb_location = CAMERA_FB_IN_DRAM;
        if (cfg->verbose) ESP_LOGW(TAG, "Using DRAM (PSRAM unavailable)");
    }

    esp_err_t err = esp_camera_init(&esp_cfg);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "esp_camera_init failed: 0x%x", err);
        return err;
    }

    sensor_t *s = esp_camera_sensor_get();
    uint16_t pid = s->id.PID;
    ESP_LOGI(TAG, "Camera PID: 0x%04x", pid);
    if (pid == 0x3660 || pid == 0x60) {
        configure_ov3660(s, cfg->jpeg_quality);
    } else {
        ESP_LOGW(TAG, "Unknown sensor, but continuing");
    }

    s_initialized = true;
    return ESP_OK;
}

esp_err_t camera_capture(const char *save_path, uint8_t **out_buffer, size_t *out_len) {
    if (!s_initialized) {
        ESP_LOGE(TAG, "Camera not initialised");
        return ESP_ERR_INVALID_STATE;
    }

    camera_fb_t *fb = esp_camera_fb_get();
    if (!fb) {
        ESP_LOGE(TAG, "Frame capture failed");
        return ESP_FAIL;
    }

    s_last_frame_size = fb->len;

    // Save to file if requested
    if (save_path != NULL) {
        FILE *f = fopen(save_path, "wb");
        if (f == NULL) {
            ESP_LOGE(TAG, "Failed to open %s", save_path);
            esp_camera_fb_return(fb);
            return ESP_FAIL;
        }
        size_t written = fwrite(fb->buf, 1, fb->len, f);
        fclose(f);
        if (written != fb->len) {
            ESP_LOGE(TAG, "Write error: wrote %d of %d bytes", written, fb->len);
            esp_camera_fb_return(fb);
            return ESP_FAIL;
        }
        ESP_LOGI(TAG, "Saved %s (%d bytes)", save_path, fb->len);
    }

    // Return buffer if requested
    if (out_buffer != NULL && out_len != NULL) {
        *out_buffer = (uint8_t*)malloc(fb->len);
        if (*out_buffer == NULL) {
            ESP_LOGE(TAG, "Out buffer malloc failed");
            esp_camera_fb_return(fb);
            return ESP_ERR_NO_MEM;
        }
        memcpy(*out_buffer, fb->buf, fb->len);
        *out_len = fb->len;
    }

    esp_camera_fb_return(fb);
    return ESP_OK;
}

size_t camera_get_last_frame_size(void) {
    return s_last_frame_size;
}

esp_err_t camera_deinit(void) {
    if (!s_initialized) return ESP_OK;
    esp_camera_deinit();
    s_initialized = false;
    ESP_LOGI(TAG, "Camera deinitialised");
    return ESP_OK;
}