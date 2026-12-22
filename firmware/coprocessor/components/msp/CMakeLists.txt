idf_component_register(SRCS "msp.c" "libmsp/src/libmsp.c"
                       INCLUDE_DIRS "." "libmsp/include"
                       REQUIRES esp_driver_uart
                       )
