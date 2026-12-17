#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <errno.h>
#include <sys/socket.h>
#include <netinet/in.h>
#include <arpa/inet.h>

#include "esp_wifi.h"
#include "esp_event.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "nvs_flash.h"
#include "esp_err.h"
#include "driver/gpio.h"

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/event_groups.h"

#include "esp_camera.h"
#include "esp_jpeg_enc.h"
#include "camera.h"
#include "MLX90642_depends.h"

#include "vl53l5cx_api.h"

#include "secret.h" // Contains Wi-Fi credentials and other sensitive information

#if !defined(WIFI_SSID) || !defined(WIFI_PASSWORD)
#error "Please define WIFI_SSID and WIFI_PASSWORD in secret.h"
#endif

#define CAM_I2C_PORT 0
#define CAM_SDA_GPIO GPIO_NUM_48
#define CAM_SCL_GPIO GPIO_NUM_47
#define CAM_I2C_FREQ 400000 // 400 kHz for MLX90642 and OV5640
#define THERMAL_SENSOR_WIDTH 32
#define THERMAL_SENSOR_HEIGHT 24
#define THERMAL_PIXEL_COUNT (THERMAL_SENSOR_WIDTH * THERMAL_SENSOR_HEIGHT)
#define THERMAL_MAX_FRAME_SIZE_BYTES (5 * 1024) // 5 KiB to be safe
static jpeg_enc_handle_t thermal_jpeg_encoder = NULL;
static int16_t thermal_raw_frame[THERMAL_PIXEL_COUNT] = {0};
static uint8_t thermal_gray8_frame[THERMAL_PIXEL_COUNT] = {0};
static uint8_t thermal_jpeg_frame[THERMAL_MAX_FRAME_SIZE_BYTES] = {0};
static int32_t thermal_jpeg_frame_len = 0;

#define TOF_I2C_PORT I2C_NUM_1
#define TOF_SDA_GPIO GPIO_NUM_21
#define TOF_SCL_GPIO GPIO_NUM_16
#define TOF_I2C_FREQ 1000000
#define TOF_RESOLUTION VL53L5CX_RESOLUTION_4X4
#define TOF_REFRESH_RATE 30
VL53L5CX_Configuration tof[TOF_COUNT];
VL53L5CX_ResultsData tof_results[TOF_COUNT];
uint8_t tof_is_alive[TOF_COUNT] = {0};
uint8_t tof_is_ready[TOF_COUNT] = {0};

static uint16_t wait_before_reset = 1000;
static const char *MAIN_TAG = "MAIN";

void app_main(void)
{
    // esp_log_level_set("*", ESP_LOG_WARN);
    //  Uncomment the line below to disable all logs
    //  esp_log_level_set("*", ESP_LOG_NONE);

    // Initialize the thermal sensor
    if (MLX90642_init(CAM_I2C_FREQ, CAM_I2C_PORT, CAM_SDA_GPIO, CAM_SCL_GPIO) != 0)
    {
        ESP_LOGE(MAIN_TAG, "Thermal Initialization Failure");
        vTaskDelay(pdMS_TO_TICKS(wait_before_reset));
        esp_restart();
    }

    // Initialize the JPEG encoder for thermal images
    jpeg_enc_config_t enc_cfg = DEFAULT_JPEG_ENC_CONFIG();
    enc_cfg.width = THERMAL_SENSOR_WIDTH;
    enc_cfg.height = THERMAL_SENSOR_HEIGHT;
    enc_cfg.src_type = JPEG_PIXEL_FORMAT_GRAY;
    enc_cfg.subsampling = JPEG_SUBSAMPLE_GRAY;
    enc_cfg.quality = 100;
    if (jpeg_enc_open(&enc_cfg, &thermal_jpeg_encoder) != JPEG_ERR_OK)
    {
        ESP_LOGE(MAIN_TAG, "JPEG Encoder Initialization Failure");
        vTaskDelay(pdMS_TO_TICKS(wait_before_reset));
        esp_restart();
    }

    if (jpeg_enc_process(thermal_jpeg_encoder, thermal_gray8_frame, THERMAL_PIXEL_COUNT,
                         thermal_jpeg_frame, sizeof(thermal_jpeg_frame), (int *)&thermal_jpeg_frame_len) != JPEG_ERR_OK)
    {
        ESP_LOGE(MAIN_TAG, "Initial JPEG frame generation failed");
        vTaskDelay(pdMS_TO_TICKS(wait_before_reset));
        esp_restart();
    }

    // Initialize the camera
    if (init_camera(CAM_I2C_PORT) != ESP_OK)
    {
        ESP_LOGE(MAIN_TAG, "Camera Initialization Failure");
        vTaskDelay(pdMS_TO_TICKS(wait_before_reset));
        esp_restart();
    }

    // Initialize the ToF sensors
    for (int i = 0; i < TOF_COUNT; i++)
    {
        gpio_reset_pin((gpio_num_t)tof_lpn_pins[i]);
        gpio_set_direction((gpio_num_t)tof_lpn_pins[i], GPIO_MODE_OUTPUT);
        gpio_set_level((gpio_num_t)tof_lpn_pins[i], 0);
    }
    if (VL53L5CX_I2C_init(TOF_I2C_PORT, TOF_SDA_GPIO, TOF_SCL_GPIO, TOF_I2C_FREQ, 0) != 0)
    {
        ESP_LOGE(MAIN_TAG, "ToF I2C Initialization Failure");
        vTaskDelay(pdMS_TO_TICKS(wait_before_reset));
        esp_restart();
    }
    for (int i = 0; i < TOF_COUNT; i++)
    {
        gpio_set_level((gpio_num_t)tof_lpn_pins[i], 1);
        vTaskDelay(pdMS_TO_TICKS(10)); // Wait for the sensor to power up
        tof[i].platform.address = VL53L5CX_DEFAULT_I2C_ADDRESS;
        tof[i].platform.index = i;
        if (vl53l5cx_is_alive(&tof[i], &tof_is_alive[i]) != VL53L5CX_STATUS_OK || !tof_is_alive[i])
        {
            ESP_LOGE(MAIN_TAG, "ToF Sensor %d is not alive", i);
            vTaskDelay(pdMS_TO_TICKS(wait_before_reset));
            esp_restart();
        }
        if (vl53l5cx_init(&tof[i]) != VL53L5CX_STATUS_OK)
        {
            ESP_LOGE(MAIN_TAG, "ToF Sensor %d Initialization Failure", i);
            vTaskDelay(pdMS_TO_TICKS(wait_before_reset));
            esp_restart();
        }
        if (vl53l5cx_set_i2c_address(&tof[i], tof_addresses[i]) != VL53L5CX_STATUS_OK)
        {
            ESP_LOGE(MAIN_TAG, "ToF Sensor %d I2C Address Setting Failure", i);
            vTaskDelay(pdMS_TO_TICKS(wait_before_reset));
            esp_restart();
        }
        tof[i].platform.address = tof_addresses[i];

        if (vl53l5cx_set_resolution(&tof[i], TOF_RESOLUTION) != VL53L5CX_STATUS_OK)
        {
            ESP_LOGE(MAIN_TAG, "ToF Sensor %d Resolution Setting Failure", i);
            vTaskDelay(pdMS_TO_TICKS(wait_before_reset));
            esp_restart();
        }
        if (vl53l5cx_set_ranging_frequency_hz(&tof[i], TOF_REFRESH_RATE) != VL53L5CX_STATUS_OK)
        {
            ESP_LOGE(MAIN_TAG, "ToF Sensor %d Ranging Frequency Setting Failure", i);
            vTaskDelay(pdMS_TO_TICKS(wait_before_reset));
            esp_restart();
        }
        if (vl53l5cx_set_ranging_mode(&tof[i], VL53L5CX_RANGING_MODE_CONTINUOUS) != VL53L5CX_STATUS_OK)
        {
            ESP_LOGE(MAIN_TAG, "ToF Sensor %d Ranging Mode Setting Failure", i);
            vTaskDelay(pdMS_TO_TICKS(wait_before_reset));
            esp_restart();
        }
        if (vl53l5cx_start_ranging(&tof[i]) != VL53L5CX_STATUS_OK)
        {
            ESP_LOGE(MAIN_TAG, "ToF Sensor %d Ranging Start Failure", i);
            vTaskDelay(pdMS_TO_TICKS(wait_before_reset));
            esp_restart();
        }
        ESP_LOGI(MAIN_TAG, "ToF Sensor %d initialized at I2C address 0x%02X", i, tof_addresses[i]);

        // TODO: Create a task to monitor interrupts from the ToF sensors and read data when available
    }

    while (1)
    {
        camera_fb_t *pic = esp_camera_fb_get(); // Get the camera frame buffer
        // use pic->buf to access the image
        // pic->len is the size of the buffer
        esp_camera_fb_return(pic); // Return the frame buffer back to the driver for reuse
    }
}