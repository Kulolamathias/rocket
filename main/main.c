/**
 * @file main.c
 * @brief Camera + SD card + Load cell + MPU6050 (optional).
 * 
 * CONFIGURATION – change these macros to adjust behaviour
 */
#define LOADCELL_SAMPLE_HZ     10      // Hz, read from HX711
#define LOADCELL_LOG_HZ        10       // Hz, flush to SD card
#define LOADCELL_SCALE_N_PC    0.000095f   // N per raw count (calibrate)

#define MPU_SAMPLE_HZ          50      // Hz, read from MPU6050 (50 max)
#define MPU_LOG_HZ             10       // Hz, flush to SD card

// Set to 1 to print load cell force to serial (every sample)
#define PRINT_LOADCELL         1

// -------------------------------------------------------------------

#include <stdio.h>
#include <string.h>
#include <math.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "esp_rom_sys.h"
#include "driver/gpio.h"
#include "camera_driver.h"
#include "sd_card.h"

static const char *TAG = "MAIN";

/* ============================================================
 * HX711 LOAD CELL DRIVER (bit‑bang)
 * ============================================================ */
#define HX711_SCK_PIN   GPIO_NUM_19
#define HX711_DOUT_PIN  GPIO_NUM_20
#define SCK_PULSE_US    1
#define DOUT_TIMEOUT_MS 100

static int32_t s_offset_raw = 0;
static float   s_scale_n_per_count = LOADCELL_SCALE_N_PC;

static inline void sck_high(void) {
    gpio_set_level(HX711_SCK_PIN, 1);
    esp_rom_delay_us(SCK_PULSE_US);
}
static inline void sck_low(void) {
    gpio_set_level(HX711_SCK_PIN, 0);
    esp_rom_delay_us(2);
}

static esp_err_t loadcell_init(void) {
    gpio_config_t io = {
        .pin_bit_mask = (1ULL << HX711_SCK_PIN),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
    };
    ESP_ERROR_CHECK(gpio_config(&io));
    gpio_set_level(HX711_SCK_PIN, 0);
    io.pin_bit_mask = (1ULL << HX711_DOUT_PIN);
    io.mode = GPIO_MODE_INPUT;
    io.pull_up_en = GPIO_PULLUP_ENABLE;
    ESP_ERROR_CHECK(gpio_config(&io));
    ESP_LOGI(TAG, "HX711 init OK");
    return ESP_OK;
}

static esp_err_t loadcell_read_raw(int32_t *raw) {
    int64_t start = esp_timer_get_time();
    while (gpio_get_level(HX711_DOUT_PIN) == 1) {
        if ((esp_timer_get_time() - start) > (DOUT_TIMEOUT_MS * 1000))
            return ESP_ERR_TIMEOUT;
        vTaskDelay(1);
    }
    int32_t val = 0;
    for (int i = 0; i < 24; i++) {
        sck_high();
        val = (val << 1) | gpio_get_level(HX711_DOUT_PIN);
        sck_low();
    }
    sck_high(); sck_low();   // 25th pulse
    if (val & 0x800000) val |= 0xFF000000;
    *raw = val;
    return ESP_OK;
}

static esp_err_t loadcell_read_force(float *force) {
    int32_t raw;
    esp_err_t ret = loadcell_read_raw(&raw);
    if (ret != ESP_OK) return ret;
    *force = (raw - s_offset_raw) * s_scale_n_per_count;
    return ESP_OK;
}

static esp_err_t loadcell_tare(void) {
    int32_t sum = 0;
    int cnt = 0;
    for (int i = 0; i < 10; i++) {
        int32_t v;
        if (loadcell_read_raw(&v) == ESP_OK) {
            sum += v;
            cnt++;
        }
        vTaskDelay(pdMS_TO_TICKS(50));
    }
    if (!cnt) return ESP_FAIL;
    s_offset_raw = sum / cnt;
    ESP_LOGI(TAG, "Loadcell tare offset: %ld", s_offset_raw);
    return ESP_OK;
}

static inline void loadcell_set_scale(float scale) {
    s_scale_n_per_count = scale;
}

/* ============================================================
 * MPU6050 DRIVER (bit‑bang I2C) – optional
 * ============================================================ */
#define MPU_SDA_PIN     GPIO_NUM_1
#define MPU_SCL_PIN     GPIO_NUM_2
#define MPU_ADDR        0x68
#define ACCEL_SCALE_4G  9.81f / 8192.0f
#define GYRO_SCALE_500  500.0f / 65.5f

static SemaphoreHandle_t sd_mutex = NULL;  // shared with load cell and camera
static bool mpu_running = false;
static bool lc_running = false;

// MPU ring buffer
typedef struct {
    int64_t ts;
    float ax, ay, az;
    float gx, gy, gz;
    float roll, pitch, yaw;
} mpu_sample_t;
static mpu_sample_t mpu_buf[512];
static volatile uint32_t mpu_wr = 0, mpu_rd = 0;

// Load cell ring buffer
typedef struct { int64_t ts; float force; } lc_sample_t;
static lc_sample_t lc_buf[256];
static volatile uint32_t lc_wr = 0, lc_rd = 0;

/* ----- bit‑bang I2C functions for MPU ----- */
static inline void i2c_delay(void) { esp_rom_delay_us(5); }
static void i2c_start(void) {
    gpio_set_level(MPU_SDA_PIN, 1);
    gpio_set_level(MPU_SCL_PIN, 1);
    i2c_delay();
    gpio_set_level(MPU_SDA_PIN, 0);
    i2c_delay();
    gpio_set_level(MPU_SCL_PIN, 0);
    i2c_delay();
}
static void i2c_stop(void) {
    gpio_set_level(MPU_SDA_PIN, 0);
    gpio_set_level(MPU_SCL_PIN, 1);
    i2c_delay();
    gpio_set_level(MPU_SDA_PIN, 1);
    i2c_delay();
}
static void i2c_write_bit(bool bit) {
    gpio_set_level(MPU_SDA_PIN, bit ? 1 : 0);
    i2c_delay();
    gpio_set_level(MPU_SCL_PIN, 1);
    i2c_delay();
    gpio_set_level(MPU_SCL_PIN, 0);
    i2c_delay();
}
static bool i2c_read_bit(void) {
    gpio_set_level(MPU_SDA_PIN, 1);
    i2c_delay();
    gpio_set_level(MPU_SCL_PIN, 1);
    i2c_delay();
    bool bit = gpio_get_level(MPU_SDA_PIN);
    gpio_set_level(MPU_SCL_PIN, 0);
    i2c_delay();
    return bit;
}
static void i2c_write_byte(uint8_t byte) {
    for (int i = 7; i >= 0; i--) {
        i2c_write_bit((byte >> i) & 1);
    }
    i2c_read_bit(); // ACK
}
static uint8_t i2c_read_byte(bool ack) {
    uint8_t byte = 0;
    for (int i = 7; i >= 0; i--) {
        byte = (byte << 1) | i2c_read_bit();
    }
    i2c_write_bit(ack ? 0 : 1);
    return byte;
}
static esp_err_t mpu_write_reg(uint8_t reg, uint8_t data) {
    i2c_start();
    i2c_write_byte(MPU_ADDR << 1);
    i2c_write_byte(reg);
    i2c_write_byte(data);
    i2c_stop();
    return ESP_OK;
}
static esp_err_t mpu_read_regs(uint8_t reg, uint8_t *buf, size_t len) {
    i2c_start();
    i2c_write_byte(MPU_ADDR << 1);
    i2c_write_byte(reg);
    i2c_start();
    i2c_write_byte((MPU_ADDR << 1) | 1);
    for (size_t i = 0; i < len; i++) {
        buf[i] = i2c_read_byte(i < len - 1);
    }
    i2c_stop();
    return ESP_OK;
}
static void i2c_pins_init(void) {
    gpio_config_t io = {
        .pin_bit_mask = (1ULL << MPU_SDA_PIN) | (1ULL << MPU_SCL_PIN),
        .mode = GPIO_MODE_OUTPUT_OD,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    ESP_ERROR_CHECK(gpio_config(&io));
    gpio_set_level(MPU_SDA_PIN, 1);
    gpio_set_level(MPU_SCL_PIN, 1);
}
static esp_err_t mpu_init_hw(void) {
    i2c_pins_init();
    mpu_write_reg(0x6B, 0x00);
    vTaskDelay(pdMS_TO_TICKS(100));
    uint8_t whoami;
    esp_err_t ret = mpu_read_regs(0x75, &whoami, 1);
    if (ret != ESP_OK || whoami != 0x68) {
        ESP_LOGE(TAG, "MPU not detected (WHO_AM_I=0x%02X)", whoami);
        return ESP_ERR_NOT_FOUND;
    }
    mpu_write_reg(0x19, 0x00);
    mpu_write_reg(0x1A, 0x01);
    mpu_write_reg(0x1C, 0x08);
    mpu_write_reg(0x1D, 0x00);
    mpu_write_reg(0x1B, 0x08);
    return ESP_OK;
}
static esp_err_t mpu_read_all(float *ax, float *ay, float *az,
                              float *gx, float *gy, float *gz,
                              float *roll, float *pitch) {
    uint8_t buf[14];
    esp_err_t ret = mpu_read_regs(0x3B, buf, 14);
    if (ret != ESP_OK) return ret;
    int16_t ax_raw = (int16_t)((buf[0]<<8)|buf[1]);
    int16_t ay_raw = (int16_t)((buf[2]<<8)|buf[3]);
    int16_t az_raw = (int16_t)((buf[4]<<8)|buf[5]);
    int16_t gx_raw = (int16_t)((buf[8]<<8)|buf[9]);
    int16_t gy_raw = (int16_t)((buf[10]<<8)|buf[11]);
    int16_t gz_raw = (int16_t)((buf[12]<<8)|buf[13]);
    *ax = ax_raw * ACCEL_SCALE_4G;
    *ay = ay_raw * ACCEL_SCALE_4G;
    *az = az_raw * ACCEL_SCALE_4G;
    *gx = gx_raw * GYRO_SCALE_500;
    *gy = gy_raw * GYRO_SCALE_500;
    *gz = gz_raw * GYRO_SCALE_500;
    float roll_rad = atan2f(*ay, *az);
    float pitch_rad = atan2f(-*ax, sqrtf(*ay * *ay + *az * *az));
    *roll = roll_rad * 180.0f / M_PI;
    *pitch = pitch_rad * 180.0f / M_PI;
    return ESP_OK;
}

/* ============================================================
 * TASKS
 * ============================================================ */

// Load cell reader task – reads at LOADCELL_SAMPLE_HZ, fills ring buffer
static void lc_reader_task(void *arg) {
    TickType_t period = pdMS_TO_TICKS(1000 / LOADCELL_SAMPLE_HZ);
    TickType_t last = xTaskGetTickCount();
    while (lc_running) {
        float f;
        if (loadcell_read_force(&f) == ESP_OK) {
            // Print to serial if enabled (every sample)
#if PRINT_LOADCELL
            ESP_LOGI("LC", "Force: %.3f N", f);
#endif
            uint32_t next = (lc_wr + 1) % 256;
            if (next != lc_rd) {
                lc_buf[lc_wr].ts = esp_timer_get_time() / 1000;
                lc_buf[lc_wr].force = f;
                lc_wr = next;
            } else {
                ESP_LOGW(TAG, "Load cell buffer full");
            }
        }
        vTaskDelayUntil(&last, period);
    }
    vTaskDelete(NULL);
}

// Load cell writer task – flushes buffer to SD at LOADCELL_LOG_HZ
static void lc_writer_task(void *arg) {
    bool header = false;
    uint32_t flush_ms = 1000 / LOADCELL_LOG_HZ;
    while (lc_running) {
        vTaskDelay(pdMS_TO_TICKS(flush_ms));
        if (lc_rd == lc_wr) continue;
        xSemaphoreTake(sd_mutex, portMAX_DELAY);
        FILE *f = fopen("/sdcard/loadcell.csv", "a");
        if (f) {
            if (!header) {
                fseek(f, 0, SEEK_END);
                if (ftell(f) == 0) fprintf(f, "timestamp_ms,force_N\n");
                header = true;
            }
            while (lc_rd != lc_wr) {
                fprintf(f, "%lld,%.3f\n", (long long)lc_buf[lc_rd].ts, lc_buf[lc_rd].force);
                lc_rd = (lc_rd + 1) % 256;
            }
            fclose(f);
        }
        xSemaphoreGive(sd_mutex);
    }
    vTaskDelete(NULL);
}

// MPU reader task – reads at MPU_SAMPLE_HZ, fills ring buffer
static void mpu_reader_task(void *arg) {
    TickType_t period = pdMS_TO_TICKS(1000 / MPU_SAMPLE_HZ);
    TickType_t last = xTaskGetTickCount();
    while (mpu_running) {
        float ax, ay, az, gx, gy, gz, roll, pitch;
        if (mpu_read_all(&ax, &ay, &az, &gx, &gy, &gz, &roll, &pitch) == ESP_OK) {
            uint32_t next = (mpu_wr + 1) % 512;
            if (next != mpu_rd) {
                mpu_sample_t *s = &mpu_buf[mpu_wr];
                s->ts = esp_timer_get_time() / 1000;
                s->ax = ax; s->ay = ay; s->az = az;
                s->gx = gx; s->gy = gy; s->gz = gz;
                s->roll = roll; s->pitch = pitch; s->yaw = 0.0f;
                mpu_wr = next;
            } else {
                ESP_LOGW(TAG, "MPU buffer full");
            }
        }
        vTaskDelayUntil(&last, period);
    }
    vTaskDelete(NULL);
}

// MPU writer task – flushes buffer to SD at MPU_LOG_HZ
static void mpu_writer_task(void *arg) {
    bool header = false;
    uint32_t flush_ms = 1000 / MPU_LOG_HZ;
    while (mpu_running) {
        vTaskDelay(pdMS_TO_TICKS(flush_ms));
        if (mpu_rd == mpu_wr) continue;
        xSemaphoreTake(sd_mutex, portMAX_DELAY);
        FILE *f = fopen("/sdcard/mpu.csv", "a");
        if (f) {
            if (!header) {
                fseek(f, 0, SEEK_END);
                if (ftell(f) == 0) {
                    fprintf(f, "timestamp_ms,ax,ay,az,gx,gy,gz,roll,pitch,yaw\n");
                }
                header = true;
            }
            while (mpu_rd != mpu_wr) {
                mpu_sample_t *s = &mpu_buf[mpu_rd];
                fprintf(f, "%lld,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.2f,%.2f,%.2f\n",
                        (long long)s->ts,
                        s->ax, s->ay, s->az,
                        s->gx, s->gy, s->gz,
                        s->roll, s->pitch, s->yaw);
                mpu_rd = (mpu_rd + 1) % 512;
            }
            fclose(f);
        }
        xSemaphoreGive(sd_mutex);
    }
    vTaskDelete(NULL);
}

/* ============================================================
 * MAIN
 * ============================================================ */
void app_main(void) {
    ESP_ERROR_CHECK(sd_mount());

    sd_mutex = xSemaphoreCreateMutex();
    if (!sd_mutex) {
        ESP_LOGE(TAG, "Mutex creation failed");
        return;
    }

    // Load cell
    ESP_ERROR_CHECK(loadcell_init());
    ESP_ERROR_CHECK(loadcell_tare());
    loadcell_set_scale(LOADCELL_SCALE_N_PC);
    lc_running = true;
    xTaskCreate(lc_reader_task, "lc_read", 4096, NULL, 10, NULL);
    xTaskCreate(lc_writer_task, "lc_write", 4096, NULL, 6, NULL);

    // MPU – optional
    esp_err_t mpu_err = mpu_init_hw();
    if (mpu_err == ESP_OK) {
        mpu_running = true;
        xTaskCreate(mpu_reader_task, "mpu_read", 4096, NULL, 12, NULL);
        xTaskCreate(mpu_writer_task, "mpu_write", 4096, NULL, 6, NULL);
        ESP_LOGI(TAG, "MPU logging started (%d Hz read, %d Hz flush)", MPU_SAMPLE_HZ, MPU_LOG_HZ);
    } else {
        ESP_LOGW(TAG, "MPU not found – continuing without IMU");
    }

    // Camera
    cam_config_t cfg = cam_config_default();
    cfg.verbose = true;
    ESP_ERROR_CHECK(camera_init(&cfg));

    // Camera loop (1 Hz, shared mutex)
    int img_num = 1;
    char path[64];
    TickType_t last = xTaskGetTickCount();
    const TickType_t period = pdMS_TO_TICKS(1000);

    while (1) {
        xSemaphoreTake(sd_mutex, portMAX_DELAY);
        snprintf(path, sizeof(path), "/sdcard/photos/pic_%04d.jpg", img_num++);
        esp_err_t ret = camera_capture(path, NULL, NULL);
        xSemaphoreGive(sd_mutex);
        if (ret == ESP_OK) {
            ESP_LOGI(TAG, "Captured %s", path);
        } else {
            ESP_LOGE(TAG, "Camera capture failed");
        }
        vTaskDelayUntil(&last, period);
    }
}