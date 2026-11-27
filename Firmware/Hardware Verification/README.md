# Hardware Verification

## Overview
This folder contains test codes used to verify the functionality and communication of the hardware components for the 2-Axis Active Gimbal Cup Holder project.

## Hardware Components

### 1. ESP32 Connection Test
- Verify successful code uploading to the ESP32.

### 2. MPU6050 Sensor Test
- Verify I2C communication between the MPU6050 and ESP32.
- Measure real-time Pitch and Roll angles.
- Confirm sensor response to changes in orientation.

### 3. ST3215 Motor Test
- Verify UART communication between the ESP32 and ST3215 servo motor.
- Read the motor's current encoder position.
- Test motor rotation and position control.

## Objective
To ensure that each hardware component operates correctly 

## Development Environment
- Arduino IDE
- ESP32
- MPU6050 (GY-521)
- Feetech ST3215
- MPU6050_light Library
- SCServo Library
