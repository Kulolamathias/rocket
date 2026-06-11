#include "loadcell_logger.h"
#include "loadcell_driver.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include <string.h>

static const char *TAG = "LC_LOGGER";

// Ring buffer structure
typedef struct {
    int64_t timestamp_ms;
    float force_n;
} loadcell_sample_t;

static loadcell_sample_t s_buffer[LOADCELL_BUFFER_SIZE];
static volatile uint32_t s_write_idx = 0;
static volatile uint32_t s_read_idx = 0;

static SemaphoreHandle_t s_sd_mutex = NULL;
static TaskHandle_t s_reader_task = NULL;
static TaskHandle_t s_logger_task = NULL;

// Prototypes
static void loadcell_reader_task(void *arg);
static void loadcell_logger_task(void *arg);

esp_err_t loadcell_logger_start(void)
{
    // Create mutex for SD card access
    s_sd_mutex = xSemaphoreCreateMutex();
    if (!s_sd_mutex) return ESP_ERR_NO_MEM;

    // Initialise hardware
    ESP_ERROR_CHECK(loadcell_init());
    ESP_ERROR_CHECK(loadcell_tare());
    loadcell_set_scale(LOADCELL_SCALE_N_PER_COUNT); // you need to define this value

    // Create reader task (high priority for accurate timing)
    BaseType_t ret = xTaskCreate(loadcell_reader_task, "lc_read", 4096, NULL, 10, &s_reader_task);
    if (ret != pdPASS) return ESP_ERR_NO_MEM;

    // Create logger task (lower priority)
    ret = xTaskCreate(loadcell_logger_task, "lc_log", 4096, NULL, 5, &s_logger_task);
    if (ret != pdPASS) return ESP_ERR_NO_MEM;

    ESP_LOGI(TAG, "Load cell logger started (%d Hz read, %d Hz log)", 
             LOADCELL_SAMPLE_RATE_HZ, LOADCELL_LOG_RATE_HZ);
    return ESP_OK;
}

void* loadcell_get_sd_mutex(void)
{
    return (void*) s_sd_mutex;
}

// ---------- Reader Task (high frequency) ----------
static void loadcell_reader_task(void *arg)
{
    TickType_t period_ticks = pdMS_TO_TICKS(1000 / LOADCELL_SAMPLE_RATE_HZ);
    TickType_t last_wake = xTaskGetTickCount();

    while (1) {
        float force_n;
        esp_err_t ret = loadcell_read_force(&force_n);
        if (ret == ESP_OK) {
            int64_t now_ms = esp_timer_get_time() / 1000;
            uint32_t next_idx = (s_write_idx + 1) % LOADCELL_BUFFER_SIZE;
            if (next_idx != s_read_idx) {
                s_buffer[s_write_idx].timestamp_ms = now_ms;
                s_buffer[s_write_idx].force_n = force_n;
                s_write_idx = next_idx;
            } else {
                ESP_LOGW(TAG, "Ring buffer full – sample dropped");
            }
            // Optional: print to serial at full rate (may be noisy)
            // printf("%lld,%.3f\n", (long long)now_ms, force_n);
        } else {
            ESP_LOGW(TAG, "Read error: %d", ret);
        }
        vTaskDelayUntil(&last_wake, period_ticks);
    }
}

// ---------- Logger Task (low frequency, writes to SD) ----------
static void loadcell_logger_task(void *arg)
{
    uint32_t log_interval_ms = 1000 / LOADCELL_LOG_RATE_HZ;
    FILE *f = NULL;
    bool header_written = false;

    while (1) {
        vTaskDelay(pdMS_TO_TICKS(log_interval_ms));

        // Copy all pending samples from ring buffer
        if (s_read_idx == s_write_idx) continue; // nothing new

        // Lock SD card mutex
        xSemaphoreTake(s_sd_mutex, portMAX_DELAY);

        // Open file in append mode
        f = fopen("/sdcard/loadcell.csv", "a");
        if (!f) {
            ESP_LOGE(TAG, "Failed to open loadcell.csv");
            xSemaphoreGive(s_sd_mutex);
            continue;
        }

        // Write header if file is empty
        if (!header_written) {
            fseek(f, 0, SEEK_END);
            if (ftell(f) == 0) {
                fprintf(f, "timestamp_ms,force_N\n");
            }
            header_written = true;
        }

        // Flush all pending samples
        while (s_read_idx != s_write_idx) {
            loadcell_sample_t *s = &s_buffer[s_read_idx];
            fprintf(f, "%lld,%.3f\n", (long long)s->timestamp_ms, s->force_n);
            s_read_idx = (s_read_idx + 1) % LOADCELL_BUFFER_SIZE;
        }
        fclose(f);
        xSemaphoreGive(s_sd_mutex);

        ESP_LOGD(TAG, "Logged batch of samples to SD");
    }
}