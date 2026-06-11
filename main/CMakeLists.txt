idf_component_register(
    SRCS "main.c"
    INCLUDE_DIRS "include"
    REQUIRES 
        sd_card 
        data_logger 
        camera_driver 
        esp_timer 
        # loadcell 
        # mpu
)