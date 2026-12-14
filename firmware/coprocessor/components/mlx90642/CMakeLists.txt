idf_component_register(SRCS "MLX90642_depends.c" "MLX90642.c"
                        INCLUDE_DIRS "."
                        REQUIRES esp_driver_i2c esp_driver_gpio
                        )