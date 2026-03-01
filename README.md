# EdgeAI IMU Real Inference (nRF5340-DK / nRF54L15-DK)

This repository is a project that executes EdgeAI inference based on accelerometer (MPU6050) data using nRF5340-DK and nRF54L15-DK.

## Overview

Motion data acquired from the accelerometer is processed in real-time, and inference is performed by an AI model on the edge device.

## Demo

*   **Zephyr(RTOS) Gesture AI on nRF54L15-DK**
    https://youtu.be/2-GhQpLSbMU
*   **Zephyr(RTOS) Gesture AI on nRF5340-DK**
    https://youtu.be/w9QXOwScOtE

## Edge Impulse Model

You need to create and download your own Edge Impulse model for this project.

1.  Create a project on [Edge Impulse](https://www.edgeimpulse.com/).
2.  Collect data and train a model.
3.  Deploy as a **C++ library**.
4.  Download and extract the library content (`edge-impulse-sdk`, `model-parameters`, `tflite-model`) into the root of this repository.


## Hardware Requirements

*   **Development Boards**:
    *   Nordic Semiconductor nRF5340-DK
    *   Nordic Semiconductor nRF54L15-DK
*   **Sensor**:
    *   InvenSense MPU6050 (Accelerometer/Gyroscope)

## Wiring


Based on the configuration in `boards/***.overlay`, connect the MPU6050 to the following pins:

| MPU6050 Pin | nRF***-DK Pin | Remarks |
| :--- | :--- | :--- |
| VCC | VDD (3.3V) | |
| GND | GND | |
| SDA | **P1.11** | I2C1 SDA |
| SCL | **P1.12** | I2C1 SCL |

## Build and Flash

Build using the nRF Connect SDK (NCS) environment.

## License

SPDX-License-Identifier: Apache-2.0
