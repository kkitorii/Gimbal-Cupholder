# Electrical System Design

## 1. Overview

The electrical system is designed to control a two-axis active self-leveling cup holder using an ESP32 microcontroller, an MPU6050 IMU sensor, and two ST3215 serial bus servo motors.

The system consists of four main sections:

- Power supply and protection
- Microcontroller
- Orientation sensing
- Two-axis motor actuation

## 2. Wiring Diagram

The wiring diagram was created using Cirkit Designer.

## 3. Hardware Components

| Component | Specification | Quantity |
|---|---|---:|
| Battery | 3S1P Li-ion, 10.8V, 2450mAh | 1 |
| XT60 Connector | Power connector | 1 pair |
| Inline Fuse Holder | 10A fuse (provisional) | 1 |
| Power Switch | DC rocker switch | 1 |
| WAGO 221-415 | 5-port power distribution connector | 2 |
| LM2596 | DC-DC buck converter | 1 |
| ESP32-DevKitC | Microcontroller | 1 |
| MPU6050 (GY-521) | 6-axis IMU sensor | 1 |
| Bus Servo Adapter (A) | UART serial bus interface | 1 |
| FEETECH ST3215 | 12V, 30kg·cm serial bus servo | 2 |

## 4. Power Supply and Distribution

The battery supplies power through an XT60 connector, an inline fuse, and a main power switch.

Two WAGO connectors distribute positive and negative power separately to the following components:

- Bus Servo Adapter 1
- Bus Servo Adapter 2
- LM2596 buck converter

The LM2596 reduces the battery voltage to 5V for the ESP32. The MPU6050 receives 3.3V from the ESP32.

All components share a common electrical ground.

## 5. Pin Configuration

### MPU6050 – ESP32 (I2C)

| MPU6050 | ESP32 |
|---|---|
| VCC | 3V3 |
| GND | GND |
| SDA | GPIO21 |
| SCL | GPIO22 |

### Bus Servo Adapters – ESP32 (UART)

| Signal | Adapter 1 | Adapter 2 |
|---|---|---|
| TX | GPIO17 | GPIO25 |
| RX | GPIO16 | GPIO26 |
| GND | Common GND | Common GND |

Both servo adapters are intended to operate with jumper configuration A.

### Bus Servo Adapter – ST3215

| Adapter | Servo Motor |
|---|---|
| D | DATA |
| V | VCC |
| G | GND |

Each adapter independently controls one servo motor for either the pitch or roll axis.

## 6. Operating Principle

The MPU6050 measures acceleration and angular velocity to estimate the orientation of the cup holder.

The ESP32 processes the sensor data and calculates target motor positions to compensate for angular disturbances.

The target positions are transmitted through two independent UART interfaces to the servo adapters. The ST3215 motors use their internal position feedback and control functions to track the commanded positions.


## 8. Assembly Precautions

- Adjust and verify the LM2596 output voltage to 5V before connecting the ESP32.
- Verify compatibility with the fully charged battery voltage of 12.6V.
- Confirm the appropriate fuse rating and wire current capacity.
- Verify the physical pin assignments of the servo adapters and motors.
- Keep the positive and negative WAGO distribution connectors electrically isolated from each other.

The current wiring diagram represents the proposed electrical design and has not yet been validated through physical testing.
