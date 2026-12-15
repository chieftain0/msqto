/**
 *
 * Copyright (c) 2021 STMicroelectronics.
 * All rights reserved.
 *
 * This software is licensed under terms that can be found in the LICENSE file
 * in the root directory of this software component.
 * If no LICENSE file comes with this software, it is provided AS-IS.
 *
 ******************************************************************************
 */

#include "tof_platform.h"

static const char *TAG_TOF = "TOF";

const uint8_t tof_lpn_pins[TOF_COUNT] = {GPIO_NUM_2, GPIO_NUM_9, GPIO_NUM_7, GPIO_NUM_5, GPIO_NUM_4, GPIO_NUM_14};
const uint8_t tof_int_pins[TOF_COUNT] = {GPIO_NUM_1, GPIO_NUM_12, GPIO_NUM_8, GPIO_NUM_6, GPIO_NUM_3, GPIO_NUM_13};
const uint8_t tof_addresses[TOF_COUNT] = {TOF_DEFAULT_ADDR + 0, TOF_DEFAULT_ADDR + 1, TOF_DEFAULT_ADDR + 2,
										  TOF_DEFAULT_ADDR + 3, TOF_DEFAULT_ADDR + 4, TOF_DEFAULT_ADDR + 5};
VL53L5CX_Platform tof_platform[TOF_COUNT];

static i2c_master_bus_config_t tof_master_bus_config;
static i2c_master_bus_handle_t tof_master_bus_handle;
static i2c_device_config_t tof_device_config[TOF_COUNT];
static i2c_master_dev_handle_t tof_device_handle[TOF_COUNT];

static bool i2c_established = false;
static uint8_t sda_pin;
static uint8_t scl_pin;

uint8_t VL53L5CX_I2C_init(uint8_t i2c_port, uint8_t sda, uint8_t scl, uint32_t freq, uint8_t int_pllup)
{
	sda_pin = sda;
	scl_pin = scl;

	tof_master_bus_config = (i2c_master_bus_config_t){
		.clk_source = I2C_CLK_SRC_DEFAULT,
		.i2c_port = i2c_port,
		.scl_io_num = scl_pin,
		.sda_io_num = sda_pin,
		.glitch_ignore_cnt = 7,
		.flags.enable_internal_pullup = int_pllup,
	};

	if (i2c_new_master_bus(&tof_master_bus_config, &tof_master_bus_handle) != ESP_OK)
	{
		ESP_LOGE(TAG_TOF, "Failed to initialize I2C master bus");
		return 1;
	}

	for (int i = 0; i < TOF_COUNT; i++)
	{
		tof_device_config[i] = (i2c_device_config_t){
			.dev_addr_length = I2C_ADDR_BIT_LEN_7,
			.device_address = tof_addresses[i],
			.scl_speed_hz = freq,
		};

		if (i2c_master_bus_add_device(tof_master_bus_handle, &tof_device_config[i], &tof_device_handle[i]) != ESP_OK)
		{
			ESP_LOGE(TAG_TOF, "Failed to initialize I2C device %d", i);
			return 1;
		}
	}

	i2c_established = true;
	ESP_LOGI(TAG_TOF, "I2C master bus initialized successfully");
	return 0;
}

uint8_t VL53L5CX_RdByte(VL53L5CX_Platform *p_platform, uint16_t RegisterAdress, uint8_t *p_value)
{
	uint8_t status = 255;

	ESP_LOGI(TAG_TOF, "VL53L5CX_RdByte: RegisterAdress=0x%04X", RegisterAdress);

	if (p_platform == NULL || p_value == NULL)
	{
		ESP_LOGE(TAG_TOF, "VL53L5CX_RdByte: Invalid platform or value pointer");
		return status;
	}

	if (i2c_established == false)
	{
		ESP_LOGE(TAG_TOF, "I2C not established");
		return status;
	}

	uint8_t dev_index = p_platform->index;
	uint8_t buffer[2] = {(uint8_t)((RegisterAdress >> 8) & 0xFF), (uint8_t)(RegisterAdress & 0xFF)};

	if (i2c_master_transmit_receive(tof_device_handle[dev_index], buffer, sizeof(buffer), p_value, 1, TOF_I2C_TIMEOUT) != ESP_OK)
	{
		ESP_LOGE(TAG_TOF, "VL53L5CX_RdByte: Failed to receive I2C data");
		return status;
	}

	ESP_LOGI(TAG_TOF, "VL53L5CX_RdByte: Successfully received I2C data: value=0x%02X", *p_value);

	/* Need to be implemented by customer. This function returns 0 if OK */
	status = 0;
	return status;
}

uint8_t VL53L5CX_WrByte(VL53L5CX_Platform *p_platform, uint16_t RegisterAdress, uint8_t value)
{
	uint8_t status = 255;

	ESP_LOGI(TAG_TOF, "VL53L5CX_WrByte: RegisterAdress=0x%04X, value=0x%02X", RegisterAdress, value);

	if (p_platform == NULL)
	{
		ESP_LOGE(TAG_TOF, "VL53L5CX_WrByte: Invalid platform or value pointer");
		return status;
	}

	if (i2c_established == false)
	{
		ESP_LOGE(TAG_TOF, "I2C not established");
		return status;
	}

	uint8_t dev_index = p_platform->index;
	uint8_t buffer[3] = {(uint8_t)((RegisterAdress >> 8) & 0xFF), (uint8_t)(RegisterAdress & 0xFF), value};

	if (i2c_master_transmit(tof_device_handle[dev_index], buffer, sizeof(buffer), TOF_I2C_TIMEOUT) != ESP_OK)
	{
		ESP_LOGE(TAG_TOF, "VL53L5CX_WrByte: Failed to transmit I2C data");
		return status;
	}

	ESP_LOGI(TAG_TOF, "VL53L5CX_WrByte: Successfully transmitted I2C data");

	/* Need to be implemented by customer. This function returns 0 if OK */

	status = 0;
	return status;
}

uint8_t VL53L5CX_WrMulti(VL53L5CX_Platform *p_platform, uint16_t RegisterAdress, uint8_t *p_values, uint32_t size)
{
	uint8_t status = 255;

	if (p_platform == NULL || p_values == NULL || size == 0)
	{
		ESP_LOGE(TAG_TOF, "VL53L5CX_WrMulti: Invalid platform or value pointer");
		return status;
	}

	if (i2c_established == false)
	{
		ESP_LOGE(TAG_TOF, "I2C not established");
		return status;
	}

	uint8_t dev_index = p_platform->index;
	uint8_t buffer[2] = {(uint8_t)((RegisterAdress >> 8) & 0xFF), (uint8_t)(RegisterAdress & 0xFF)};

	i2c_master_transmit_multi_buffer_info_t multi_buffer[2] = {
		{.write_buffer = buffer, .buffer_size = sizeof(buffer)},
		{.write_buffer = p_values, .buffer_size = size},
	};

	if (i2c_master_multi_buffer_transmit(tof_device_handle[dev_index],
										 multi_buffer, sizeof(multi_buffer) / sizeof(i2c_master_transmit_multi_buffer_info_t),
										 TOF_I2C_TIMEOUT) != ESP_OK)
	{
		ESP_LOGE(TAG_TOF, "VL53L5CX_WrMulti: Failed to transmit I2C data");
		return status;
	}

	ESP_LOGI(TAG_TOF, "VL53L5CX_WrMulti: Successfully transmitted I2C data");

	/* Need to be implemented by customer. This function returns 0 if OK */
	status = 0;
	return status;
}

uint8_t VL53L5CX_RdMulti(VL53L5CX_Platform *p_platform, uint16_t RegisterAdress, uint8_t *p_values, uint32_t size)
{
	uint8_t status = 255;

	ESP_LOGI(TAG_TOF, "VL53L5CX_RdMulti: RegisterAdress=0x%04X, size=%d", RegisterAdress, (int)size);

	if (p_platform == NULL || p_values == NULL || size == 0)
	{
		ESP_LOGE(TAG_TOF, "VL53L5CX_RdMulti: Invalid platform or value pointer");
		return status;
	}

	if (i2c_established == false)
	{
		ESP_LOGE(TAG_TOF, "I2C not established");
		return status;
	}

	uint8_t dev_index = p_platform->index;
	uint8_t buffer[2] = {(uint8_t)((RegisterAdress >> 8) & 0xFF), (uint8_t)(RegisterAdress & 0xFF)};

	if (i2c_master_transmit_receive(tof_device_handle[dev_index], buffer, sizeof(buffer), p_values, size, TOF_I2C_TIMEOUT) != ESP_OK)
	{
		ESP_LOGE(TAG_TOF, "VL53L5CX_RdMulti: Failed to receive I2C data");
		return status;
	}

	ESP_LOGI(TAG_TOF, "VL53L5CX_RdMulti: Successfully received I2C data");

	/* Need to be implemented by customer. This function returns 0 if OK */
	status = 0;
	return status;
}

uint8_t VL53L5CX_Reset_Sensor(VL53L5CX_Platform *p_platform)
{
	uint8_t status = 0;

	/* (Optional) Need to be implemented by customer. This function returns 0 if OK */

	/* Set pin LPN to LOW */
	/* Set pin AVDD to LOW */
	/* Set pin VDDIO  to LOW */
	VL53L5CX_WaitMs(p_platform, 100);

	/* Set pin LPN of to HIGH */
	/* Set pin AVDD of to HIGH */
	/* Set pin VDDIO of  to HIGH */
	VL53L5CX_WaitMs(p_platform, 100);

	return status;
}

void VL53L5CX_SwapBuffer(uint8_t *buffer, uint16_t size)
{
	uint32_t tmp;

	for (uint32_t i = 0; i < size; i += 4)
	{
		memcpy(&tmp, &buffer[i], sizeof(uint32_t));
		tmp = __builtin_bswap32(tmp);
		memcpy(&buffer[i], &tmp, sizeof(uint32_t));
	}
}

uint8_t VL53L5CX_WaitMs(VL53L5CX_Platform *p_platform, uint32_t TimeMs)
{
	uint8_t status = 255;

	vTaskDelay(pdMS_TO_TICKS(TimeMs));
	status = 0;

	/* Need to be implemented by customer. This function returns 0 if OK */

	return status;
}
