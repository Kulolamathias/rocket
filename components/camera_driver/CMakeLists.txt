idf_component_register(SRCS "camera_driver.c"
                       INCLUDE_DIRS "include"
                       REQUIRES driver esp32-camera esp_psram main)