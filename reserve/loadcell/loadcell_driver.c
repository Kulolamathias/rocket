/**
 * @file loadcell_driver.c
 * @brief Simple bit‑bang HX711 driver for ESP‑IDF.
 */

#include "loadcell_driver.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char *TAG = "LOADCELL";

/* Pin definitions – change if needed */
#define HX711_SCK_PIN   GPIO_NUM_19
#define HX711_DOUT_PIN  GPIO_NUM_20

/* Timing constants (microseconds) */
#define SCK_PULSE_WIDTH_US  1      /* > 0.2 µs is enough */
#define SCK_PERIOD_US       2      /* 2 µs between rising edges */
#define DOUT_TIMEOUT_MS     100    /* Max wait for DOUT to go low */

/* Internal static variables */
static int32_t   s_offset_raw = 0;      /* Tare offset (raw counts) */
static float     s_scale_n_per_count = 1.0f; /* Scale factor (N / raw count) */

/* ------------------------------------------------------------------------
 * Low‑level GPIO operations
 * ------------------------------------------------------------------------ */
static inline void sck_high(void) {
    gpio_set_level(HX711_SCK_PIN, 1);
    esp_rom_delay_us(SCK_PULSE_WIDTH_US);
}

static inline void sck_low(void) {
    gpio_set_level(HX711_SCK_PIN, 0);
    esp_rom_delay_us(SCK_PERIOD_US - SCK_PULSE_WIDTH_US);
}

/* ------------------------------------------------------------------------
 * Public API
 * ------------------------------------------------------------------------ */
esp_err_t loadcell_init(void)
{
    // Configure SCK as output, initial low
    gpio_config_t io_conf = {
        .pin_bit_mask = (1ULL << HX711_SCK_PIN),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    esp_err_t ret = gpio_config(&io_conf);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to configure SCK pin %d", HX711_SCK_PIN);
        return ret;
    }
    gpio_set_level(HX711_SCK_PIN, 0);

    // Configure DOUT as input with pull‑up (HX711 is open‑drain)
    io_conf.pin_bit_mask = (1ULL << HX711_DOUT_PIN);
    io_conf.mode = GPIO_MODE_INPUT;
    io_conf.pull_up_en = GPIO_PULLUP_ENABLE;
    io_conf.pull_down_en = GPIO_PULLDOWN_DISABLE;
    ret = gpio_config(&io_conf);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to configure DOUT pin %d", HX711_DOUT_PIN);
        return ret;
    }

    ESP_LOGI(TAG, "HX711 initialised on SCK=%d, DOUT=%d", HX711_SCK_PIN, HX711_DOUT_PIN);
    return ESP_OK;
}

esp_err_t loadcell_read_raw(int32_t *raw_val)
{
    if (raw_val == NULL) return ESP_ERR_INVALID_ARG;

    /* Wait for DOUT to go low (data ready) */
    int64_t start_us = esp_timer_get_time();
    while (gpio_get_level(HX711_DOUT_PIN) == 1) {
        if ((esp_timer_get_time() - start_us) > (DOUT_TIMEOUT_MS * 1000)) {
            ESP_LOGW(TAG, "HX711 timeout – no data ready");
            return ESP_ERR_TIMEOUT;
        }
        vTaskDelay(pdMS_TO_TICKS(1)); /* yield to other tasks */
    }

    /* Read 24 bits, MSB first, signed two's complement */
    int32_t value = 0;
    for (int i = 0; i < 24; i++) {
        sck_high();
        value = (value << 1) | gpio_get_level(HX711_DOUT_PIN);
        sck_low();
    }

    /* Extra 25th clock pulse to set gain to 128 (default) */
    sck_high();
    sck_low();

    /* Sign extend from 24 to 32 bits */
    if (value & 0x800000) {
        value |= 0xFF000000;
    }

    *raw_val = value;
    return ESP_OK;
}

esp_err_t loadcell_read_force(float *force_n)
{
    if (force_n == NULL) return ESP_ERR_INVALID_ARG;

    int32_t raw;
    esp_err_t ret = loadcell_read_raw(&raw);
    if (ret != ESP_OK) return ret;

    float force = (raw - s_offset_raw) * s_scale_n_per_count;
    *force_n = force;
    return ESP_OK;
}

esp_err_t loadcell_tare(void)
{
    const int samples = 10;
    int32_t sum = 0;
    int valid = 0;

    ESP_LOGI(TAG, "Taring load cell – keep unloaded...");
    for (int i = 0; i < samples; i++) {
        int32_t raw;
        esp_err_t ret = loadcell_read_raw(&raw);
        if (ret == ESP_OK) {
            sum += raw;
            valid++;
        } else {
            ESP_LOGW(TAG, "Tare sample %d failed", i);
        }
        vTaskDelay(pdMS_TO_TICKS(50)); /* allow HX711 to settle */
    }
    if (valid == 0) {
        ESP_LOGE(TAG, "Tare failed – no valid readings");
        return ESP_FAIL;
    }
    s_offset_raw = sum / valid;
    ESP_LOGI(TAG, "Tare offset = %ld", s_offset_raw);
    return ESP_OK;
}

void loadcell_set_scale(float scale_n_per_count)
{
    s_scale_n_per_count = scale_n_per_count;
    ESP_LOGI(TAG, "Scale set to %.6f N/count", s_scale_n_per_count);
}
