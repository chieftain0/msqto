/*
 * Betaflight unified target config: MSQTO (STM32H743VIH6)
 */

#pragma once

#define FC_TARGET_MCU STM32H743

#define BOARD_NAME MSQTO
#define MANUFACTURER_ID CUST

#define SYSTEM_HSE_MHZ 16

// ---- Gyro/Acc: ICM-40609-D on SPI1 (needs Betaflight 2025.12+) ----
// If the build reports "no accelerometer driver", add USE_ACC and USE_GYRO.
#define USE_ACCGYRO_ICM40609D

#define SPI1_SCK_PIN PA5
#define SPI1_SDI_PIN PA6 // MISO
#define SPI1_SDO_PIN PA7 // MOSI
#define GYRO_1_SPI_INSTANCE SPI1
#define GYRO_1_CS_PIN PA4 // software CS
#define GYRO_1_EXTI_PIN PC4
#define GYRO_1_ALIGN CW180_DEG_FLIP // verify in the 3D view

// ---- Blackbox flash: W25Q128JV on SPI3 ----
#define SPI3_SCK_PIN PC10
#define SPI3_SDI_PIN PC11 // MISO
#define SPI3_SDO_PIN PC12 // MOSI
#define USE_FLASH
#define USE_FLASH_W25Q128FV // covers W25Q128JV
#define FLASH_SPI_INSTANCE SPI3
#define FLASH_CS_PIN PA15 // needs external 10k pull-up to 3V3 (JTDI)
#define DEFAULT_BLACKBOX_DEVICE BLACKBOX_DEVICE_FLASH

// ---- UARTs ----
#define UART1_TX_PIN PB14 // ESP32-S3 (MSP RC)
#define UART1_RX_PIN PB15
#define UART3_TX_PIN PD8 // telemetry
#define UART3_RX_PIN PD9
#define UART5_TX_PIN PB13 // pads (AF14)
#define UART5_RX_PIN PB12 // pads (AF14)

// ---- Motors: TIM2 CH1..CH4 on PA0..PA3 ----
#define MOTOR1_PIN PA0
#define MOTOR2_PIN PA1
#define MOTOR3_PIN PA2
#define MOTOR4_PIN PA3

// ---- LED strip: WS2812B ----
// Both LED sets are daisy-chained on PB4 (TIM3_CH1).
#define USE_LED_STRIP
#define LED_STRIP_PIN PB4

// TIMER_PIN_MAP(index, pin, timer option, DMA option)
#define TIMER_PIN_MAPPING                                                          \
    TIMER_PIN_MAP(0, MOTOR1_PIN, 1, 0)    /* TIM2_CH1, verify with `timer show` */ \
    TIMER_PIN_MAP(1, MOTOR2_PIN, 1, 1)    /* TIM2_CH2 */                           \
    TIMER_PIN_MAP(2, MOTOR3_PIN, 1, 2)    /* TIM2_CH3 */                           \
    TIMER_PIN_MAP(3, MOTOR4_PIN, 1, 3)    /* TIM2_CH4 */                           \
    TIMER_PIN_MAP(4, LED_STRIP_PIN, 1, 4) /* TIM3_CH1, DMA option must differ from motors */

#define DEFAULT_DSHOT_BITBANG DSHOT_BITBANG_ON

// ---- RX: MSP from the ESP32 (no separate receiver) ----
#define DEFAULT_RX_FEATURE FEATURE_RX_MSP
#define MSP_UART SERIAL_PORT_USART1

#define USE_RANGEFINDER
#define USE_ALTITUDE_HOLD

#define ADC_VBAT_PIN PC1
#define DEFAULT_VOLTAGE_METER_SOURCE VOLTAGE_METER_ADC
#define ADC_INSTANCE ADC1
#define ADC1_DMA_OPT 5

#define DEFAULT_CURRENT_METER_SOURCE CURRENT_METER_NONE