idf_component_register(SRCS "tof_platform.c" "vl53l5cx_api.c"
                        INCLUDE_DIRS "."
                        REQUIRES esp_driver_i2c esp_driver_gpio
                        )