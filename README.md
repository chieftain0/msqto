# msqto

<img src="logo.png" alt="Logo" width="50%">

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


    IMU <-->|SPI| MCU
    FLASH <-->|SPI| MCU
    MOTOR1 <-->|DSHOT| MCU
    MOTOR2 <-->|DSHOT| MCU
    MOTOR3 <-->|DSHOT| MCU
    MOTOR4 <-->|DSHOT| MCU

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
    ESP <-->|I2C| TOF1
    ESP <-->|I2C| MLX
    ESP <-->|I2C| CAM
    ESP <-->|DVP| CAM

    MCU <-->|"UART"| ESP
    MCU <-->|"UART"| ESP
```
