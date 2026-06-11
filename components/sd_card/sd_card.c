/**
 * @file components/sd_card/sd_card.c
 * @author Matthithyahu
 * @date 2026/05/31
 * @brief SDMMC 1‑bit mode using GPIO39(CLK),38(CMD),40(D0).
 */

#include <stdio.h>
#include <string.h>
#include <sys/unistd.h>
#include <sys/stat.h>
#include "esp_log.h"
#include "esp_vfs_fat.h"
#include "sdmmc_cmd.h"
#include "driver/sdmmc_host.h"
#include "sd_card.h"
#include "app_config.h"

static const char *TAG = "SD_CARD";
static sdmmc_card_t *s_card = NULL;
static bool s_mounted = false;
static char s_mount_point[32] = {0};

esp_err_t sd_mount(void)
{
    if (s_mounted) {
        ESP_LOGW(TAG, "SD card already mounted");
        return ESP_ERR_INVALID_STATE;
    }

    /* Configure SDMMC host – slot 1 works, slot 0 also works */
    sdmmc_host_t host = SDMMC_HOST_DEFAULT();
    host.slot = SDMMC_HOST_SLOT_1;   // can be changed to 0 if needed
    host.max_freq_khz = 20000;       // 20 MHz

    /* Configure pins – only CLK, CMD, D0 (1‑bit mode) */
    sdmmc_slot_config_t slot_config = SDMMC_SLOT_CONFIG_DEFAULT();
    slot_config.clk = PIN_SDMMC_CLK;
    slot_config.cmd = PIN_SDMMC_CMD;
    slot_config.d0 = PIN_SDMMC_D0;
    slot_config.d1 = PIN_SDMMC_D1;
    slot_config.d2 = PIN_SDMMC_D2;
    slot_config.d3 = PIN_SDMMC_D3;
    slot_config.width = 1;
    slot_config.flags |= SDMMC_SLOT_FLAG_INTERNAL_PULLUP;

    /* Mount FAT filesystem */
    esp_vfs_fat_sdmmc_mount_config_t mount_config = {
        .format_if_mount_failed = false,
        .max_files = 5,
        .allocation_unit_size = 16 * 1024
    };

    strlcpy(s_mount_point, SD_MOUNT_POINT, sizeof(s_mount_point));
    esp_err_t ret = esp_vfs_fat_sdmmc_mount(s_mount_point, &host, &slot_config, &mount_config, &s_card);

    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to mount SD card (error 0x%x)", ret);
        return ret;
    }

    s_mounted = true;
    uint64_t size_mb = ((uint64_t)s_card->csd.capacity) * s_card->csd.sector_size / (1024 * 1024);
    ESP_LOGI(TAG, "SD card mounted (1‑bit), size: %llu MB", size_mb);
    return ESP_OK;
}

esp_err_t sd_unmount(void)
{
    if (!s_mounted) {
        return ESP_ERR_INVALID_STATE;
    }

    esp_err_t ret = esp_vfs_fat_sdcard_unmount(s_mount_point, s_card);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to unmount SD card: 0x%x", ret);
        return ret;
    }
    s_card = NULL;
    s_mounted = false;
    ESP_LOGI(TAG, "SD card unmounted");
    return ESP_OK;
}

esp_err_t sd_write_line(const char *path, const char *data)
{
    if (!s_mounted) {
        return ESP_ERR_NOT_FOUND;
    }
    if (path == NULL || data == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    FILE *f = fopen(path, "a");
    if (f == NULL) {
        ESP_LOGE(TAG, "Failed to open file %s for append", path);
        return ESP_FAIL;
    }

    int len = strlen(data);
    int written = fprintf(f, "%s%s", data, (len > 0 && data[len-1] == '\n') ? "" : "\n");
    fclose(f);

    if (written < 0) {
        ESP_LOGE(TAG, "Write error to %s", path);
        return ESP_FAIL;
    }
    return ESP_OK;
}

bool sd_is_mounted(void)
{
    return s_mounted;
}