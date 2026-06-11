# ESP32S3-CAM SD Card Data Logger

## Build & Flash
1. Install ESP-IDF v5.4.2
2. Open terminal in this project folder
3. `idf.py set-target esp32s3`
4. `idf.py menuconfig` (set SDMMC pins if different from app_config.h)
5. `idf.py build flash monitor`

## Functionality
- Mounts SD card (SDMMC, 4-bit) at `/sdcard`
- Logs simulated temperature and free heap every 5 seconds to `/sdcard/data/sensors.csv`
- Placeholder for camera capture (OV2640 / OV3660)

## SD Card Format
- Use FAT32 for cards >2GB (e.g., 16GB)
- Use FAT16 for 128MB card
- Format before first use if not recognized

## Notes
- Tested with ESP-IDF v5.4.2
- Modify `app_config.h` if your ESP32S3-CAM uses different SDMMC pins.