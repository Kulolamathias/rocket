#ifndef MPU_DRIVER_H
#define MPU_DRIVER_H

#include "esp_err.h"
#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Configuration macros – can be overridden in menuconfig later */
#define MPU_I2C_PORT        I2C_NUM_0
#define MPU_I2C_SDA         GPIO_NUM_1
#define MPU_I2C_SCL         GPIO_NUM_2
#define MPU_I2C_FREQ_HZ     100000

#define MPU_ADDR            0x68

/* Sensor full scale ranges */
#define MPU_ACCEL_FS_SEL_2G     0
#define MPU_ACCEL_FS_SEL_4G     1
#define MPU_ACCEL_FS_SEL_8G     2
#define MPU_ACCEL_FS_SEL_16G    3

#define MPU_GYRO_FS_SEL_250      0
#define MPU_GYRO_FS_SEL_500      1
#define MPU_GYRO_FS_SEL_1000     2
#define MPU_GYRO_FS_SEL_2000     3

/* Structure for a complete MPU sample */
typedef struct {
    float ax, ay, az;   // m/s²
    float gx, gy, gz;   // deg/s
    float roll, pitch, yaw; // degrees (roll/pitch from accel, yaw=0 for now)
} mpu_data_t;

/**
 * @brief Initialise I2C bus and MPU sensor.
 * @param accel_fs Accel full scale (MPU_ACCEL_FS_SEL_*)
 * @param gyro_fs  Gyro full scale (MPU_GYRO_FS_SEL_*)
 * @return ESP_OK on success
 */
esp_err_t mpu_init(uint8_t accel_fs, uint8_t gyro_fs);

/**
 * @brief Read all sensor data (accelerometer, gyroscope, compute roll/pitch).
 * @param out Pointer to mpu_data_t structure to fill.
 * @return ESP_OK on success, ESP_ERR_TIMEOUT on I2C error.
 */
esp_err_t mpu_read_all(mpu_data_t *out);

#ifdef __cplusplus
}
#endif

#endif /* MPU_DRIVER_H */