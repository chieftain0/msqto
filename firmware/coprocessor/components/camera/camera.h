#include "esp_camera.h"
#include "esp_log.h"

#ifndef CAMERA_H
#define CAMERA_H

#define CAM_PIN_PWDN -1  // power down is not used
#define CAM_PIN_RESET -1 // software reset will be performed
#define CAM_PIN_XCLK 41
#define CAM_PIN_SIOD -1 // 48
#define CAM_PIN_SIOC -1 // 47

#define CAM_PIN_D7 42
#define CAM_PIN_D6 40
#define CAM_PIN_D5 39
#define CAM_PIN_D4 37
#define CAM_PIN_D3 35
#define CAM_PIN_D2 33
#define CAM_PIN_D1 34
#define CAM_PIN_D0 36
#define CAM_PIN_VSYNC 44
#define CAM_PIN_HREF 43
#define CAM_PIN_PCLK 38

esp_err_t init_camera(int8_t i2c_port);
int8_t gray16_2_gray8(int16_t *src, uint8_t *dst, uint32_t pixel_count);

#endif // CAMERA_H