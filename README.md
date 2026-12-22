# msqto

<img src="logo.png" alt="Logo" width="50%">

A compact quadcopter platform for GPS-denied indoor operation, featuring six directional ToF sensors, a camera, and a thermal camera.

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

## Building and Flashing

Clone the repository with submodules:

```bash
git clone --recurse-submodules https://github.com/chieftain0/msqto.git
```

### Flight Controller Firmware

Install the required dependencies for building the firmware:

```bash
sudo apt update && sudo apt install -y git make python3 gcc-arm-none-eabi stlink-tools
```

The Flight Controller MCU runs Betaflight firmware. The build script clones the Betaflight repository, adds the necessary configurations and builds the firmware.

```bash
./msqto.sh -build_fc
```

The firmware then can be flashed to the Flight Controller MCU using the same script file with ST-Link.

```bash
./msqto.sh -flash_fc
```

### Coprocessor Firmware

Install ESP-IDF and the required dependencies for building the coprocessor firmware:

```bash
sudo apt update && sudo apt install -y eim-cli && eim install -t esp32s3
```

Build the coprocessor firmware using the provided script:

```bash
./msqto.sh -build_coproc
```

The coprocessor can be flashed using the onboard USB-UART bridge and the provided script.

```bash
./msqto.sh -flash_coproc
```

## The Team

Developed by a team of students at New York University Abu Dhabi as part of the Senior Year Capstone Project.

| **Behruz Erkinov** | **Sheena (Hsin) Chiang** | **Isaac Kim** |
| :---: | :---: | :---: |
| B.S. Electrical Engineering | B.S. Electrical Engineering | B.S. Computer Engineering |
| New York University Abu Dhabi | New York University Abu Dhabi | New York University Abu Dhabi |
| [LinkedIn](https://www.linkedin.com/in/behruzerkinov/) · [GitHub](https://github.com/chieftain0) | [LinkedIn](https://www.linkedin.com/in/hsin-chiang/) · [GitHub](https://github.com/beenzpaste) | [LinkedIn](https://www.linkedin.com/in/kimisaac0627/) · [GitHub](https://github.com/kimisaactoast) |
