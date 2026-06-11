/**
 * @file main/include/app_config.h
 * @author Matthithyahu
 * @date 2026/05/31
 * @brief FREENOVE ESP32-S3 WROOM – SD card pins (1‑bit SDMMC).
 */

#ifndef APP_CONFIG_H
#define APP_CONFIG_H

#ifdef __cplusplus
extern "C" {
#endif

/* ========== SDMMC Pins (1‑bit mode, from silkscreen) ========== */
#define PIN_SDMMC_CLK     GPIO_NUM_39   /* SD_CLK */
#define PIN_SDMMC_CMD     GPIO_NUM_38   /* SD_CMD */
#define PIN_SDMMC_D0      GPIO_NUM_40   /* SD_DATA */
/* Unused pins – set to NC */
#define PIN_SDMMC_D1      GPIO_NUM_NC
#define PIN_SDMMC_D2      GPIO_NUM_NC
#define PIN_SDMMC_D3      GPIO_NUM_NC

/* ========== Mount Point ========== */
#define SD_MOUNT_POINT    "/sdcard"

/* ========== Data Logger Settings ========== */
#define DATA_LOG_PATH     "/sdcard/data/sensors.csv"
#define LOG_INTERVAL_MS   5000          /* Log every 5 seconds */

#ifdef __cplusplus
}
#endif

#endif /* APP_CONFIG_H */