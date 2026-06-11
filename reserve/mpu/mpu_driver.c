#include "mpu_driver.h"
#include "driver/i2c.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "math.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <string.h>

static const char *TAG = "MPU_DRV";

/* Register addresses */
#define MPU_REG_SMPLRT_DIV     0x19
#define MPU_REG_CONFIG         0x1A
#define MPU_REG_GYRO_CONFIG    0x1B
#define MPU_REG_ACCEL_CONFIG   0x1C
#define MPU_REG_ACCEL_CONFIG2  0x1D
#define MPU_REG_PWR_MGMT_1     0x6B
#define MPU_REG_WHO_AM_I       0x75

#define MPU_ACCEL_XOUT_H       0x3B
#define MPU_ACCEL_XOUT_L       0x3C
#define MPU_ACCEL_YOUT_H       0x3D
#define MPU_ACCEL_YOUT_L       0x3E
#define MPU_ACCEL_ZOUT_H       0x3F
#define MPU_ACCEL_ZOUT_L       0x40
#define MPU_TEMP_OUT_H         0x41
#define MPU_TEMP_OUT_L         0x42
#define MPU_GYRO_XOUT_H        0x43
#define MPU_GYRO_XOUT_L        0x44
#define MPU_GYRO_YOUT_H        0x45
#define MPU_GYRO_YOUT_L        0x46
#define MPU_GYRO_ZOUT_H        0x47
#define MPU_GYRO_ZOUT_L        0x48

/* Scaling factors (depends on chosen FS) */
static float accel_scale = 0.0f;   // (m/s²) per LSB
static float gyro_scale  = 0.0f;   // (deg/s) per LSB

static esp_err_t i2c_write_byte(uint8_t reg, uint8_t data)
{
    return i2c_master_write_to_device(MPU_I2C_PORT, MPU_ADDR, &reg, 1, &data, 1, pdMS_TO_TICKS(100));
}

static esp_err_t i2c_read_bytes(uint8_t reg, uint8_t *buf, size_t len)
{
    return i2c_master_write_read_device(MPU_I2C_PORT, MPU_ADDR, &reg, 1, buf, len, pdMS_TO_TICKS(100));
}

esp_err_t mpu_init(uint8_t accel_fs, uint8_t gyro_fs)
{
    // Configure I2C
    i2c_config_t conf = {
        .mode = I2C_MODE_MASTER,
        .sda_io_num = MPU_I2C_SDA,
        .scl_io_num = MPU_I2C_SCL,
        .sda_pullup_en = GPIO_PULLUP_ENABLE,
        .scl_pullup_en = GPIO_PULLUP_ENABLE,
        .master.clk_speed = MPU_I2C_FREQ_HZ,
    };
    esp_err_t ret = i2c_param_config(MPU_I2C_PORT, &conf);
    if (ret != ESP_OK) return ret;
    ret = i2c_driver_install(MPU_I2C_PORT, conf.mode, 0, 0, 0);
    if (ret != ESP_OK) return ret;

    // Wake up MPU (write 0x00 to PWR_MGMT_1)
    ret = i2c_write_byte(MPU_REG_PWR_MGMT_1, 0x00);
    if (ret != ESP_OK) return ret;
    vTaskDelay(pdMS_TO_TICKS(100));

    // Verify WHO_AM_I
    uint8_t whoami;
    ret = i2c_read_bytes(MPU_REG_WHO_AM_I, &whoami, 1);
    if (ret != ESP_OK || whoami != 0x68) {
        ESP_LOGE(TAG, "MPU not found (WHO_AM_I = 0x%02X)", whoami);
        return ESP_ERR_NOT_FOUND;
    }

    // Set sample rate: 1 kHz / (1 + SMPLRT_DIV). For 1 kHz, set divisor = 0.
    i2c_write_byte(MPU_REG_SMPLRT_DIV, 0x00);
    // Set DLPF (low pass filter) – use gyro bandwidth 184 Hz, accel 184 Hz
    i2c_write_byte(MPU_REG_CONFIG, 0x01);

    // Set accel full scale
    uint8_t accel_cfg = (accel_fs << 3);
    i2c_write_byte(MPU_REG_ACCEL_CONFIG, accel_cfg);
    // Set accel digital filter (ACCEL_CONFIG2) to 0x00 (no averaging, 218.1 Hz)
    i2c_write_byte(MPU_REG_ACCEL_CONFIG2, 0x00);

    // Set gyro full scale
    uint8_t gyro_cfg = (gyro_fs << 3);
    i2c_write_byte(MPU_REG_GYRO_CONFIG, gyro_cfg);

    // Compute scaling factors
    switch (accel_fs) {
        case MPU_ACCEL_FS_SEL_2G:  accel_scale = 9.81f / 16384.0f; break; // 16384 LSB/g
        case MPU_ACCEL_FS_SEL_4G:  accel_scale = 9.81f / 8192.0f;  break;
        case MPU_ACCEL_FS_SEL_8G:  accel_scale = 9.81f / 4096.0f;  break;
        case MPU_ACCEL_FS_SEL_16G: accel_scale = 9.81f / 2048.0f;  break;
        default: accel_scale = 9.81f / 16384.0f;
    }
    switch (gyro_fs) {
        case MPU_GYRO_FS_SEL_250:  gyro_scale = 250.0f / 131.0f; break; // 131 LSB/deg/s
        case MPU_GYRO_FS_SEL_500:  gyro_scale = 500.0f / 65.5f;  break;
        case MPU_GYRO_FS_SEL_1000: gyro_scale = 1000.0f / 32.8f; break;
        case MPU_GYRO_FS_SEL_2000: gyro_scale = 2000.0f / 16.4f; break;
        default: gyro_scale = 250.0f / 131.0f;
    }

    ESP_LOGI(TAG, "MPU initialised (accel_scale=%.4f, gyro_scale=%.2f)", accel_scale, gyro_scale);
    return ESP_OK;
}

esp_err_t mpu_read_all(mpu_data_t *out)
{
    if (!out) return ESP_ERR_INVALID_ARG;

    uint8_t buf[14]; // 6 accel + 2 temp (skip) + 6 gyro = 14 bytes
    esp_err_t ret = i2c_read_bytes(MPU_ACCEL_XOUT_H, buf, 14);
    if (ret != ESP_OK) return ret;

    // Parse accelerometer (16-bit signed, big-endian)
    int16_t ax_raw = (int16_t)((buf[0] << 8) | buf[1]);
    int16_t ay_raw = (int16_t)((buf[2] << 8) | buf[3]);
    int16_t az_raw = (int16_t)((buf[4] << 8) | buf[5]);

    // Parse gyroscope (starts at offset 8)
    int16_t gx_raw = (int16_t)((buf[8] << 8) | buf[9]);
    int16_t gy_raw = (int16_t)((buf[10] << 8) | buf[11]);
    int16_t gz_raw = (int16_t)((buf[12] << 8) | buf[13]);

    // Convert to physical units
    out->ax = (float)ax_raw * accel_scale;
    out->ay = (float)ay_raw * accel_scale;
    out->az = (float)az_raw * accel_scale;
    out->gx = (float)gx_raw * gyro_scale;
    out->gy = (float)gy_raw * gyro_scale;
    out->gz = (float)gz_raw * gyro_scale;

    // Compute roll and pitch from accelerometer (in degrees)
    // Roll  = atan2(ay, az)
    // Pitch = atan2(-ax, sqrt(ay^2 + az^2))
    float roll_rad = atan2f(out->ay, out->az);
    float pitch_rad = atan2f(-out->ax, sqrtf(out->ay*out->ay + out->az*out->az));
    out->roll = roll_rad * 180.0f / M_PI;
    out->pitch = pitch_rad * 180.0f / M_PI;
    out->yaw = 0.0f; // not computed from accel only

    return ESP_OK;
}