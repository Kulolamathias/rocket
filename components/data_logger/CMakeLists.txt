idf_component_register(SRCS "data_logger.c"
                       INCLUDE_DIRS "include"
                       REQUIRES sd_card esp_timer main)