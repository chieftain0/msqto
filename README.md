# msqto

![logo](logo.png)

Autonomous micro-drone for GPS-denied indoor navigation.

## Hardware Overview

```mermaid
flowchart TB
    MCU["STM32H743VIH6"]
    IMU["ICM-40609-D"]
    FLASH["W25Q128JVSIQ"]

    MOTOR1["Motor1"]
    MOTOR2["Motor2"]
    MOTOR3["Motor3"]
    MOTOR4["Motor4"]


    IMU <-->|SPI1| MCU
    FLASH <-->|SPI3| MCU
    MOTOR1 <-->|DSHOT1| MCU
    MOTOR2 <-->|DSHOT2| MCU
    MOTOR3 <-->|DSHOT3| MCU
    MOTOR4 <-->|DSHOT4| MCU

    ESP["ESP32-S3FH4R2"]
    TOF1["ToF1"]
    TOF2["ToF2"]
    TOF3["ToF3"]
    TOF4["ToF4"]
    TOF5["ToF5"]
    TOF6["ToF6"]
    MLX["MLX90642"]
    CAM["OV5640"]


    TOF1 --- TOF2 --- TOF3 --- TOF4 --- TOF5 --- TOF6
    ESP <-->|I2C1| TOF1
    ESP <-->|I2C2| MLX
    ESP <-->|I2C2| CAM
    ESP <-->|DVP| CAM


    MCU <-->|"USART1 / UART1"| ESP
    MCU <-->|"USART3 / UART2"| ESP
```
