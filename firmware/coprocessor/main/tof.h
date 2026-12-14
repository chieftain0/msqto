#ifndef TOF_H
#define TOF_H

#include "stdint.h"
#include "esp_err.h"
#include "driver/gpio.h"
#include "driver/i2c_master.h"

#define TOF_COUNT 6

#define TOF_DEFAULT_ADDR 0x29
#define TOF_ADDR_1 0x30
#define TOF_ADDR_2 0x31
#define TOF_ADDR_3 0x32
#define TOF_ADDR_4 0x33
#define TOF_ADDR_5 0x34
#define TOF_ADDR_6 0x35

extern const uint8_t tof_xshut_pins[TOF_COUNT];
extern const uint8_t tof_int_pins[TOF_COUNT];
extern const uint8_t tof_addresses[TOF_COUNT];

extern i2c_master_bus_handle_t tof_i2c_bus;
extern i2c_master_dev_handle_t tof_devices[TOF_COUNT];

esp_err_t tof_i2c_init(uint8_t tof_i2c_port, uint8_t tof_sda, uint8_t tof_scl);
#endif
