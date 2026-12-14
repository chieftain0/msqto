#include "tof.h"

#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "esp_log.h"
#include "driver/gpio.h"
#include "driver/i2c_master.h"

static const char *TAG = "TOF";

// forward, right, back, left, up, down
const uint8_t tof_xshut_pins[TOF_COUNT] = {GPIO_NUM_2, GPIO_NUM_9, GPIO_NUM_7, GPIO_NUM_5, GPIO_NUM_4, GPIO_NUM_14};
const uint8_t tof_int_pins[TOF_COUNT] = {GPIO_NUM_1, GPIO_NUM_12, GPIO_NUM_8, GPIO_NUM_6, GPIO_NUM_3, GPIO_NUM_13};
const uint8_t tof_addresses[TOF_COUNT] = {TOF_ADDR_1, TOF_ADDR_2, TOF_ADDR_3, TOF_ADDR_4, TOF_ADDR_5, TOF_ADDR_6};

i2c_master_bus_handle_t tof_i2c_bus = NULL;

i2c_master_dev_handle_t tof_devices[TOF_COUNT] = {NULL};

static esp_err_t tof_i2c_init(uint8_t tof_i2c_port, uint8_t tof_sda, uint8_t tof_scl)
{
    i2c_master_bus_config_t bus_config = {
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .i2c_port = tof_i2c_port,
        .sda_io_num = tof_sda,
        .scl_io_num = tof_scl,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = false,
    };

    return i2c_new_master_bus(&bus_config, &tof_i2c_bus);
}