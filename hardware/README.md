# Hardware

## FC MCU

* [STM32H743VIH6](https://www.st.com/resource/en/datasheet/stm32h743ai.pdf)
  * Familiar STM32 Ecosystem
  * Current and Supported by Betaflight

## Coprocessor and RF

* [ESP32-S3FH4R2](https://documentation.espressif.com/esp32-s3_datasheet_en.html)
  * WiFi 4 and Bluetooth (LE)
  * Flash (MB): 4
  * PSRAM (MB): 2
  * Communication: 2xI2C, 4xSPI, 3xUART, DVP
  * Full, per peripheral DMA

## Motors

* [HGLRC SPECTER 1002](https://www.hglrc.com/collections/10-series-motors/products/hglrc-specter-1002-21000kv-brushless-motor)
  * KV: 21000
  * Weight (g): 2.70
  * 50% Thrust (g): 31
  * 100% Thrust (g): 71
  * Max Current (A): 8.90
  * *Note:* Thurst and Max Current Consumption values are for Gemfan 1635 3-Blade 40mm Propellers

* [GEPRC SPEEDX2 1002](https://geprc.com/product/geprc-speedx2-1002-25000kv-18000kv-motor/)
  * KV: 25000
  * Weight (g): 2.50
  * 50% Thrust (g): 37
  * 100% Thrust (g): 83
  * Max Current (A): 10.6
  * *Note:* Thurst and Max Current Consumption values are for Gemfan 1635 3-Blade 40mm Propellers

## ESC

* [STSPIN32F0](https://www.st.com/content/ccc/resource/technical/document/datasheet/group3/4a/93/f4/8d/fb/ac/4b/18/DM00330483/files/DM00330483.pdf/jcr:content/translations/en.DM00330483.pdf)

* [CSD87350Q5D](https://www.ti.com/lit/ds/symlink/csd87350q5d.pdf)

## Sensors

* [ICM-40609-D](https://www.digikey.com/en/products/detail/tdk-invensense/ICM-40609-D/19200630)
  * Native SPI
  * Official Betaflight Support

* [VL53L5CX](https://www.st.com/resource/en/datasheet/vl53l5cx.pdf)
  * Max Range (m): 4.0
  * Min Range (cm): 4.0
  * Accuracy (%): $\pm$ 5
  * Update Rate (Hz): 60

* [MLX90640](https://www.digikey.com/en/products/detail/melexis-technologies-nv/MLX90640ESF-BAA-000-TU/8638463)
  * Resolution: 32x24
  * Max FPS (I2C FM+, Normalized Data): 32
  * Max FPS (I2C FM): 16
  * Communication: I2C

* [OV5640](https://cdn.sparkfun.com/datasheets/Sensors/LightImaging/OV5640_datasheet.pdf)
  *
  
## Battery

* EVE 30PL 18650
  * Capacity (mAh): 3000
  * Continuous Discharge Current (A) : 60
