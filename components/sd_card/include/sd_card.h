/**
 * @file components/sd_card/include/sd_card.h
 * @author Matthithyahu
 * @date 2026/05/31
 * @brief Public API for SD card (SDMMC) mount, write, unmount operations.
 */

#ifndef SD_CARD_H
#define SD_CARD_H

#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Mount SD card using SDMMC peripheral and register FAT filesystem.
 *
 * This function configures the SDMMC host (4-bit, 20 MHz), initializes
 * the card, and mounts a FAT partition under "/sdcard".
 *
 * @return
 *     - ESP_OK on success
 *     - ESP_ERR_INVALID_STATE if already mounted
 *     - ESP_ERR_NO_MEM if memory allocation failed
 *     - ESP_FAIL on mount error (no card, CRC failure, etc.)
 */
esp_err_t sd_mount(void);

/**
 * @brief Unmount SD card and deinitialize SDMMC host.
 *
 * @return
 *     - ESP_OK on success
 *     - ESP_ERR_INVALID_STATE if not mounted
 */
esp_err_t sd_unmount(void);

/**
 * @brief Write a text line (append) to a file on the SD card.
 *
 * The file is created if it does not exist. A newline is automatically
 * added at the end of the string (unless the string already ends with '\n').
 *
 * @param path Absolute path starting with "/sdcard/..."
 * @param data Null-terminated string to write (without newline).
 * @return
 *     - ESP_OK on success
 *     - ESP_ERR_NOT_FOUND if card not mounted
 *     - ESP_ERR_INVALID_ARG if path or data is NULL
 *     - ESP_FAIL on fwrite or fopen error
 */
esp_err_t sd_write_line(const char *path, const char *data);

/**
 * @brief Check if SD card is currently mounted.
 *
 * @return true if mounted, false otherwise.
 */
bool sd_is_mounted(void);

#ifdef __cplusplus
}
#endif

#endif /* SD_CARD_H */