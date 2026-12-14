#include <stdint.h>

#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "esp_camera.h"
#include "esp_jpeg_enc.h"
#include "camera.h"
#include "MLX90642_depends.h"

#define CAM_I2C_PORT 0
#define CAM_I2C_SDA_GPIO 5
#define CAM_I2C_SCL_GPIO 6
#define USE_I2C_FM
#define THERMAL_SENSOR_WIDTH 32
#define THERMAL_SENSOR_HEIGHT 24
#define THERMAL_PIXEL_COUNT (THERMAL_SENSOR_WIDTH * THERMAL_SENSOR_HEIGHT)
#define THERMAL_MAX_FRAME_SIZE_BYTES (5 * 1024) // 5 KiB to be safe
static jpeg_enc_handle_t thermal_jpeg_encoder = NULL;
static int16_t thermal_raw_frame[THERMAL_PIXEL_COUNT] = {0};
static uint8_t thermal_gray8_frame[THERMAL_PIXEL_COUNT] = {0};
static uint8_t thermal_jpeg_frame[THERMAL_MAX_FRAME_SIZE_BYTES] = {0};
static int32_t thermal_jpeg_frame_len = 0;

static uint16_t wait_before_reset = 1000;
static const char *MAIN_TAG = "MAIN";

int8_t gray16_2_gray8(int16_t *src, uint8_t *dst, uint32_t pixel_count)
{
    if (src == NULL || dst == NULL)
    {
        ESP_LOGE(MAIN_TAG, "Invalid source or destination pointer");
        return -1;
    }

    for (uint32_t i = 0; i < pixel_count; i++)
    {
        // Convert 16-bit grayscale to 8-bit by right-shifting 8 bits
        dst[i] = (uint8_t)(src[i] >> 8);
    }

    return 0;
}

static int thermal_init()
{
    int status;

#ifdef USE_I2C_FM_PLUS
    uint32_t i2c_speed = 1000000;
    uint8_t thermal_refresh_rate = MLX90642_REF_RATE_32HZ;
    uint8_t mlx90642_i2c_mode = MLX90642_I2C_MODE_FM_PLUS;
#elif defined(USE_I2C_FM)
    uint32_t i2c_speed = 400000;
    uint8_t thermal_refresh_rate = MLX90642_REF_RATE_16HZ;
    uint8_t mlx90642_i2c_mode = MLX90642_I2C_MODE_FM;
#else
#error "Please define either USE_I2C_FM_PLUS or USE_I2C_FM to set the I2C speed and mode."
#endif

    status = MLX90642_I2Cinit(CAM_I2C_PORT, SA_90642_DEFAULT, CAM_I2C_SDA_GPIO, CAM_I2C_SCL_GPIO, i2c_speed, 0);
    if (status != 0)
    {
        ESP_LOGE(MAIN_TAG, "I2C Init Failure");
        return status;
    }
    status = MLX90642_SetMeasMode(SA_90642_DEFAULT, MLX90642_CONT_MEAS_MODE);
    if (status != 0)
    {
        ESP_LOGE(MAIN_TAG, "Thermal Set MEAS Failure");
        return status;
    }
    status = MLX90642_SetOutputFormat(SA_90642_DEFAULT, MLX90642_NORMALIZED_DATA_OUTPUT);
    if (status != 0)
    {
        ESP_LOGE(MAIN_TAG, "Thermal Set Output Format Failure");
        return status;
    }
    status = MLX90642_SetRefreshRate(SA_90642_DEFAULT, thermal_refresh_rate);
    if (status != 0)
    {
        ESP_LOGE(MAIN_TAG, "Thermal Set Refresh Rate Failure");
        return status;
    }
    status = MLX90642_SetI2CMode(SA_90642_DEFAULT, mlx90642_i2c_mode);
    if (status != 0)
    {
        ESP_LOGE(MAIN_TAG, "Set I2C Mode Failure");
        return status;
    }
    status = MLX90642_GetDefect(SA_90642_DEFAULT);
    if (status != 0)
    {
        ESP_LOGE(MAIN_TAG, "Thermal Get Defect Failure");
        return status;
    }
    status = MLX90642_Init(SA_90642_DEFAULT);
    if (status != 0)
    {
        ESP_LOGE(MAIN_TAG, "Thermal Start Failure");
        return status;
    }
    return status;
}

void app_main(void)
{
    // Initialize the thermal sensor
    if (thermal_init() != 0)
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