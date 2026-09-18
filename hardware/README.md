# Hardware

## MCU 1

* [STM32H743VIH6](https://www.st.com/resource/en/datasheet/stm32h743ai.pdf)
  * Familiar STM32 Ecosystem
  * Current and Supported by Betaflight

## Communication

* [ESP32-S3FH4R2](https://documentation.espressif.com/esp32-s3_datasheet_en.html)
  * WiFi 4 and Bluetooth (LE)
  * Flash (MB): 4
  * PSRAM (MB): 2
  * Communication: 2xI2C, 4xSPI
  * Full, per peripheral DMA

## Battery

* [Molicel P30B](https://www.molicel.com/inr-18650-p30b/)
  * [Purchase Link](https://uae.microless.com/product/molicel-inr-18650-p30b-li-ion-battery-3-6v-voltage-3000mah-nominal-capacity-inr-18650-p30b/)
  * Capacity (mAh): 3000
  * Continuous Discharge Current (A) : 36

## Motors

* [HGLRC SPECTER 1002](https://www.hglrc.com/collections/10-series-motors/products/hglrc-specter-1002-21000kv-brushless-motor) with [Gemfan 1635 3-Blade 40mm Propellers]
  * KV: 21000
  * Weight (g): 2.70
  * 50% Thrust (g): 31
  * 100% Thrust (g): 71
  * Max Current (A): 8.90

* [GEPRC SPEEDX2 1002](https://geprc.com/product/geprc-speedx2-1002-25000kv-18000kv-motor/) with [Gemfan 1635 3-Blade 40mm Propellers]
  * KV: 25000
  * Weight (g): 2.50
  * 50% Thrust (g): 37
  * 100% Thrust (g): 83
  * Max Current (A): 10.6

## ESC

* [STSPIN32F0](https://www.st.com/content/ccc/resource/technical/document/datasheet/group3/4a/93/f4/8d/fb/ac/4b/18/DM00330483/files/DM00330483.pdf/jcr:content/translations/en.DM00330483.pdf)

* [SIZ340DT-T1-GE3]()
  * $V_{GS, th}$ (V) = 2.4

## Sensors

* [BMI270](https://www.bosch-sensortec.com/media/boschsensortec/downloads/datasheets/bst-bmi270-ds000.pdf)
  * Native SPI
  * Mature Betaflight Support

* [VL53L5CX](https://www.st.com/resource/en/datasheet/vl53l5cx.pdf)
  * Max Range (m): 4.0
  * Min Range (cm): 4.0
  * Accuracy (%): $\pm$ 5
  * Update Rate (Hz): 60

* [MLX90640](https://www.digikey.com/en/products/detail/melexis-technologies-nv/MLX90640ESF-BAA-000-TU/8638463)
  * Resolution: 32x24
  * Communication: I2C
