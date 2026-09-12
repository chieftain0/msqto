# Hardware

## MCU 1

* [RP2350A](https://pip-assets.raspberrypi.com/categories/1214-rp2350/documents/RP-008373-DS-2-rp2350-datasheet.pdf)
  * Hardware-implemented DSHOT

* [STM32H743VIH6](https://www.st.com/resource/en/datasheet/stm32h743ai.pdf)
  * Familiar STM32 Ecosystem
  * Current and Supported by Betaflight

## MCU 2

* [ESP32-S3FH4R2](https://documentation.espressif.com/esp32-s3_datasheet_en.html)
  * WiFi 4 and Bluetooth (LE)
  * Flash (MB): 4
  * PSRAM (MB): 2
  * Communication: 2xI2C, 4xSPI
  * Full, per peripheral DMA

## Communication

**TBD**

## Battery

* [Molicel P30B](https://www.molicel.com/inr-18650-p30b/)
  * [Purchase Link](https://uae.microless.com/product/molicel-inr-18650-p30b-li-ion-battery-3-6v-voltage-3000mah-nominal-capacity-inr-18650-p30b/)
  * Capacity (mAh): 3000
  * Continuous Discharge Current (A) : 36

## Motors

* [HGLRC SPECTER 1002](https://www.hglrc.com/collections/10-series-motors/products/hglrc-specter-1002-21000kv-brushless-motor) with [Gemfan 1635 3-Blade 40mm Propellers]
  * KV: 21000
  * Weight (g): 2.70
  * Max Thrust (g): 71
  * Max Current (A): 8.90

* [Betafpv 0802 Champion](https://betafpv.com/collections/0802-motors/products/0802-brushless-motors-2026?variant=43034729939078) with [Gemfan 1614 3-Blade 40mm Propellers](https://betafpv.com/products/gemfan-1614-3-blade-propellers-1-0mm-shaft)
  * KV: 28000
  * Weight (g): 1.95
  * Max Thrust (g): 58.2
  * Max Current (A): 9.00

## ESC

* [1S AM32 20A Brushless Motor ESC](https://ar.aliexpress.com/item/1005009130843198.html)
  * Max Current (A): 20
  * Weight (g): **TBD**

## Sensors

* [LSM6DSV16XTR](https://www.st.com/content/ccc/resource/technical/document/datasheet/group3/47/03/b2/44/47/32/4b/76/DM00741844/files/DM00741844.pdf/jcr:content/translations/en.DM00741844.pdf)
  * Native SPI
  * Betaflight recomendded alternative to ICM-42688-P

* [VL53L5CX](https://www.st.com/resource/en/datasheet/vl53l5cx.pdf)
  * Max Range (m): 4.0
  * Min Range (m): **TBD**
  * Accuracy (mm): **TBD**
  * Update Rate (Hz): 60

* [VL53L4CDV0DH/1](https://www.st.com/resource/en/datasheet/vl53l4cd.pdf)
  * Max Range (m): 1.3
  * Min Range (m): 0.04
  * Accuracy (mm): $\pm$ 1
  * Update Rate  (Hz): 100
  * Weight (g): 0.055

* [MLX90640](https://www.digikey.com/en/products/detail/melexis-technologies-nv/MLX90640ESF-BAA-000-TU/8638463)
  * Resolution: 32x24
  * Communication: I2C
