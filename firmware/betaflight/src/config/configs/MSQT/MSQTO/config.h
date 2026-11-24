/*
 * Betaflight unified target config: MSQTO (STM32H743VIH6)
 *
 * Place at: configs/MSQTO/config.h in the betaflight/config repo.
 * Verify macro names against a recent H743 config in the same tree, they
 * shift slightly between releases.
 */

#pragma once

#define FC_TARGET_MCU STM32H743

#define BOARD_NAME MSQTO
#define MANUFACTURER_ID CUST

#define SYSTEM_HSE_MHZ 16

// ---- Gyro/Acc: ICM-40609-D on SPI1 ----
// Combined define replaces the USE_ACC_SPI_* / USE_GYRO_SPI_* pair. The
// driver was added in Betaflight 2025.12, so build from 2025.12 or newer.
// USE_ACC and USE_GYRO are set automatically by common_post.h, so they are
// not defined here. If the build reports "no accelerometer driver", add them.
#define USE_ACCGYRO_ICM40609D

#define SPI1_SCK_PIN PA5
#define SPI1_SDI_PIN PA6 // MISO
#define SPI1_SDO_PIN PA7 // MOSI
#define GYRO_1_SPI_INSTANCE SPI1
#define GYRO_1_CS_PIN PA4 // software CS, not hardware NSS
#define GYRO_1_EXTI_PIN PC4
#define GYRO_1_ALIGN CW180_DEG_FLIP // chip orientation on the PCB, verify in the 3D view

// ---- Blackbox flash: W25Q128JV on SPI3 ----
#define SPI3_SCK_PIN PC10
#define SPI3_SDI_PIN PC11 // MISO
#define SPI3_SDO_PIN PC12 // MOSI
#define USE_FLASH
#define USE_FLASH_W25Q128FV // covers W25Q128JV
#define FLASH_SPI_INSTANCE SPI3
#define FLASH_CS_PIN PA15 // add an external 10k pull-up to 3V3 (JTDI at reset)
#define DEFAULT_BLACKBOX_DEVICE BLACKBOX_DEVICE_FLASH

// ---- UARTs ----
#define UART1_TX_PIN PB14 // ESP32-S3 (MSP RC)
#define UART1_RX_PIN PB15
#define UART3_TX_PIN PD8 // telemetry
#define UART3_RX_PIN PD9
#define UART5_TX_PIN PB13 // pads (UART5_TX, AF14)
#define UART5_RX_PIN PB12 // pads (UART5_RX, AF14)

// USB: built-in OTG FS on PA11/PA12 (fixed pins), VCP is enabled by default

// ---- Motors: TIM2 CH1..CH4 on PA0..PA3 ----
#define MOTOR1_PIN PA0
#define MOTOR2_PIN PA1
#define MOTOR3_PIN PA2
#define MOTOR4_PIN PA3

// ---- LED strip: WS2812B ----
// Betaflight drives a single LED strip pin. Both LED sets are daisy-chained
// (set 1 DOUT to set 2 DIN) on PB4, TIM3_CH1. PB5 (TIM3_CH2) is left unused.
#define LED_STRIP_PIN PB4

// TIMER_PIN_MAP(index, pin, timer option, DMA option)
// Confirm with `timer show` and `dma show` after the first build.
#define TIMER_PIN_MAPPING                                                                          \
    TIMER_PIN_MAP(0, MOTOR1_PIN, 1, 0)    /* intended TIM2_CH1, verify option with `timer show` */ \
    TIMER_PIN_MAP(1, MOTOR2_PIN, 1, 1)    /* TIM2_CH2 */                                           \
    TIMER_PIN_MAP(2, MOTOR3_PIN, 1, 2)    /* TIM2_CH3 */                                           \
    TIMER_PIN_MAP(3, MOTOR4_PIN, 1, 3)    /* TIM2_CH4 */                                           \
    TIMER_PIN_MAP(4, LED_STRIP_PIN, 1, 4) /* PB4, TIM3_CH1; DMA option must differ from motors (0-3) */

#define DEFAULT_DSHOT_BITBANG DSHOT_BITBANG_ON

// ---- RX: MSP from the ESP32 (no separate receiver) ----
// MSP is a receiver feature, not a serialrx provider, so no SERIALRX_UART.
// USE_RX_MSP is always on (common_pre.h), so it is not defined here.
// USE_UARTx, USE_SPI_DEVICE_x, USE_VCP and USE_DSHOT_BITBANG are also set by
// the platform and common headers and need no entries in this file.
// The ESP32 owns arming and there is no pilot takeover: bench / props-off use,
// or add an external hardware motor-power kill for anything else.
#define DEFAULT_RX_FEATURE FEATURE_RX_MSP
#define MSP_UART SERIAL_PORT_USART1 // MSP function enabled on UART1 by default

// ---- Battery voltage: single 18650 via 10k / 15k divider (VCC-10k-PC1-15k-GND) ----
// Ratio = (10k + 15k) / 15k = 1.667, so 4.2 V reads 2.52 V at the pin.
#define ADC_VBAT_PIN PC1
#define DEFAULT_VOLTAGE_METER_SOURCE VOLTAGE_METER_ADC
// DMA options must differ from motors (0-3) and the LED strip (4).
// PC1 is ADC1_INP11, so only ADC1 needs a DMA option. Confirm with `dma show`.
#define ADC_INSTANCE ADC1
#define ADC1_DMA_OPT 5
// If `dma show` reports a missing timer-update DMA for the motor timer, add
// TIMUPx_DMA_OPT here with an unused number (7 or higher).

// No current sensor on this board
#define DEFAULT_CURRENT_METER_SOURCE CURRENT_METER_NONE

// ---- Optional: enable once pins are known ----
// #define ADC_CURR_PIN                  Pxx   // only if you add a current sensor
// #define LED0_PIN                      Pxx
// #define BEEPER_PIN                    Pxx
