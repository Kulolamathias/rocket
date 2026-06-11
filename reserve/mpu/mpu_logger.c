#include "mpu_logger.h"
#include "mpu_driver.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/i2c.h"
#include <string.h>

static const char *TAG = "MPU_LOGGER";

typedef struct {
    int64_t timestamp_ms;
    float ax, ay, az;
    float gx, gy, gz;
    float roll, pitch, yaw;
} mpu_sample_t;

static mpu_sample_t s_buffer[MPU_BUFFER_SIZE];
static volatile uint32_t s_write_idx = 0;
static volatile uint32_t s_read_idx = 0;
static SemaphoreHandle_t s_sd_mutex = NULL;
static TaskHandle_t s_reader_task = NULL;
static TaskHandle_t s_writer_task = NULL;
static bool s_running = false;

static void mpu_reader_task(void *arg);
static void mpu_writer_task(void *arg);

esp_err_t mpu_logger_start(SemaphoreHandle_t sd_mutex)
{
    if (!sd_mutex) return ESP_ERR_INVALID_ARG;
    s_sd_mutex = sd_mutex;

    // Initialise MPU hardware (accel ±4g, gyro ±500 deg/s)
    esp_err_t ret = mpu_init(MPU_ACCEL_FS_SEL_4G, MPU_GYRO_FS_SEL_500);
    if (ret != ESP_OK) return ret;

    s_running = true;
    // Reader task (high priority for accurate timing)
    ret = xTaskCreate(mpu_reader_task, "mpu_read", 4096, NULL, 12, &s_reader_task);
    if (ret != pdPASS) return ESP_ERR_NO_MEM;
    // Writer task (lower priority)
    ret = xTaskCreate(mpu_writer_task, "mpu_write", 4096, NULL, 6, &s_writer_task);
    if (ret != pdPASS) return ESP_ERR_NO_MEM;

    ESP_LOGI(TAG, "MPU logger started (%d Hz read, %d Hz flush)", MPU_SAMPLE_RATE_HZ, MPU_LOG_RATE_HZ);
    return ESP_OK;
}

static void mpu_reader_task(void *arg)
{
    (void)arg;
    TickType_t period_ticks = pdMS_TO_TICKS(1000 / MPU_SAMPLE_RATE_HZ);
    TickType_t last_wake = xTaskGetTickCount();

    while (s_running) {
        mpu_data_t data;
        esp_err_t ret = mpu_read_all(&data);
        if (ret == ESP_OK) {
            int64_t now_ms = esp_timer_get_time() / 1000;
            uint32_t next = (s_write_idx + 1) % MPU_BUFFER_SIZE;
            if (next != s_read_idx) {
                s_buffer[s_write_idx].timestamp_ms = now_ms;
                s_buffer[s_write_idx].ax = data.ax;
                s_buffer[s_write_idx].ay = data.ay;
                s_buffer[s_write_idx].az = data.az;
                s_buffer[s_write_idx].gx = data.gx;
                s_buffer[s_write_idx].gy = data.gy;
                s_buffer[s_write_idx].gz = data.gz;
                s_buffer[s_write_idx].roll = data.roll;
                s_buffer[s_write_idx].pitch = data.pitch;
                s_buffer[s_write_idx].yaw = data.yaw;
                s_write_idx = next;
            } else {
                ESP_LOGW(TAG, "MPU ring buffer full");
            }
        } else {
            ESP_LOGW(TAG, "MPU read error: %d", ret);
        }
        vTaskDelayUntil(&last_wake, period_ticks);
    }
    vTaskDelete(NULL);
}

static void mpu_writer_task(void *arg)
{
    (void)arg;
    uint32_t log_interval_ms = 1000 / MPU_LOG_RATE_HZ;
    bool header_written = false;

    while (s_running) {
        vTaskDelay(pdMS_TO_TICKS(log_interval_ms));

        if (s_read_idx == s_write_idx) continue; // nothing new

        // Take SD mutex
        if (s_sd_mutex == NULL) continue;
        xSemaphoreTake(s_sd_mutex, portMAX_DELAY);

        FILE *f = fopen("/sdcard/mpu.csv", "a");
        if (!f) {
            ESP_LOGE(TAG, "Failed to open mpu.csv");
            xSemaphoreGive(s_sd_mutex);
            continue;
        }

        // Write header if file is empty
        if (!header_written) {
            fseek(f, 0, SEEK_END);
            if (ftell(f) == 0) {
                fprintf(f, "timestamp_ms,ax,ay,az,gx,gy,gz,roll,pitch,yaw\n");
            }
            header_written = true;
        }

        // Flush all pending samples
        while (s_read_idx != s_write_idx) {
            mpu_sample_t *s = &s_buffer[s_read_idx];
            fprintf(f, "%lld,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.2f,%.2f,%.2f\n",
                    (long long)s->timestamp_ms,
                    s->ax, s->ay, s->az,
                    s->gx, s->gy, s->gz,
                    s->roll, s->pitch, s->yaw);
            s_read_idx = (s_read_idx + 1) % MPU_BUFFER_SIZE;
        }
        fclose(f);
        xSemaphoreGive(s_sd_mutex);
        ESP_LOGD(TAG, "Flushed MPU data to SD");
    }
    vTaskDelete(NULL);
}