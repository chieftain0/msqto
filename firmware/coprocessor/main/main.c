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

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/event_groups.h"

#include "esp_camera.h"
#include "esp_jpeg_enc.h"
#include "camera.h"
#include "MLX90642_depends.h"

#include "tof.h"

#include "secret.h" // Contains Wi-Fi credentials and other sensitive information

#if !defined(WIFI_SSID) || !defined(WIFI_PASSWORD)
#error "Please define WIFI_SSID and WIFI_PASSWORD in secret.h"
#endif

#define CAM_I2C_PORT 0
#define CAM_SDA_GPIO GPIO_NUM_5
#define CAM_SCL_GPIO GPIO_NUM_6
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
#define TOF_I2C_FREQ 400000

static uint16_t wait_before_reset = 1000;
static const char *MAIN_TAG = "MAIN";

int8_t gray16_2_gray8(int16_t *src, uint8_t *dst, uint32_t pixel_count)
{
    if (src == NULL || dst == NULL)
    {
        ESP_LOGE(MAIN_TAG, "Invalid source or destination pointer");
        return -1;
    }

    int16_t max_val = INT16_MIN;
    int16_t min_val = INT16_MAX;

    for (uint32_t i = 0; i < pixel_count; i++)
    {
        if (src[i] > max_val)
        {
            max_val = src[i];
        }
        if (src[i] < min_val)
        {
            min_val = src[i];
        }
    }

    for (uint32_t i = 0; i < pixel_count; i++)
    {
        // Normalize the values to 8-bit range
        dst[i] = (uint8_t)((src[i] - min_val) * 255 / (max_val - min_val));
    }

    return 0;
}

void app_main(void)
{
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

    while (1)
    {
        camera_fb_t *pic = esp_camera_fb_get(); // Get the camera frame buffer
        // use pic->buf to access the image
        // pic->len is the size of the buffer
        esp_camera_fb_return(pic); // Return the frame buffer back to the driver for reuse
    }
}