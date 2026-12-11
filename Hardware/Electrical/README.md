# Electrical System Design

## 1. Overview

The electrical system is designed to control a two-axis active self-leveling cup holder using an ESP32 microcontroller, an MPU6050 IMU sensor, and two FEETECH ST3215 serial bus servo motors.

The system consists of four main sections:

- Power supply and protection
- Microcontroller
- Orientation sensing
- Two-axis motor actuation

Both servo motors are controlled through a single Bus Servo Adapter using a shared UART communication interface. Each motor is assigned a unique ID for independent position control.

## 2. Wiring Diagram

The wiring diagram was created using Cirkit Designer.

The system uses a single Bus Servo Adapter connected to the ESP32. Both ST3215 motors share the same serial communication bus.

The power distribution circuit supplies battery voltage to the servo motors and regulated 5V power to the ESP32.

## 3. Hardware Components

| Component | Specification | Quantity |
|---|---|---|
| Battery | 3S1P Li-ion, 10.8V, 2450mAh | 1 |
| XT60 Connector | Power connector | 1 pair |
| Inline Fuse | 10A | 1 |
| Main Power Switch | DC 12V, 20A | 1 |
| WAGO 221-415 | 5-port power distribution connector | 2 |
| LM2596 | DC-DC buck converter | 1 |
| ESP32-DevKitC | Microcontroller | 1 |
| MPU6050 (GY-521) | 6-axis IMU sensor | 1 |
| Bus Servo Adapter (A) | UART serial bus interface | 1 |
| FEETECH ST3215 | 12V, 30kg·cm serial bus servo | 2 |

## 4. Power Supply and Distribution

The system is powered by a 3S1P lithium-ion battery with a nominal voltage of 10.8V and a fully charged voltage of 12.6V.

The battery supplies power through an XT60 connector, an inline fuse, and a main power switch.

Two WAGO connectors distribute positive and negative power separately to the following components:

- Bus Servo Adapter
- LM2596 buck converter

The Bus Servo Adapter supplies power to both ST3215 motors through the shared servo bus.

The LM2596 reduces the battery voltage to 5V for the ESP32 through its designated 5V power input. The MPU6050 receives 3.3V from the ESP32.

All components share a common electrical ground.

## 5. Pin Configuration

### 5.1 MPU6050 – ESP32 (I2C)

| MPU6050 | ESP32 |
|---|---|
| VCC | 3V3 |
| GND | GND |
| SDA | GPIO21 |
| SCL | GPIO22 |

The MPU6050 communicates with the ESP32 through the I2C interface.

### 5.2 Bus Servo Adapter – ESP32 (UART)

| Bus Servo Adapter | ESP32 |
|---|---|
| TX | GPIO16 (RX2) |
| RX | GPIO17 (TX2) |
| GND | GND |

The Bus Servo Adapter communicates with the ESP32 through UART2.

Communication parameters:

- UART interface: Serial2
- Baud rate: 1,000,000 bps
- Data format: 8N1
- RX pin: GPIO16
- TX pin: GPIO17

The adapter is configured for UART communication using jumper configuration A.

Only one UART interface is used to control both servo motors.

### 5.3 Bus Servo Adapter – ST3215

| Bus Servo Adapter | ST3215 Motor Bus |
|---|---|
| D | DATA |
| V | VCC |
| G | GND |

Both ST3215 motors are connected to the same serial bus through the Bus Servo Adapter.

Each motor is assigned a unique communication ID.

| Motor | ID | Control Axis |
|---|---|---|
| ST3215 Motor 1 | 1 | Pitch |
| ST3215 Motor 2 | 2 | Roll |

The shared serial bus allows the ESP32 to send individual position commands to each motor based on its assigned ID.

The two motors can also receive synchronized position commands through the same UART interface.

## 6. Operating Principle

The MPU6050 measures acceleration and angular velocity to estimate the orientation of the cup holder.

The ESP32 processes the sensor data and calculates target motor positions to compensate for angular disturbances.

The target positions are transmitted through UART2 to the Bus Servo Adapter.

Although both motors share the same communication bus, each motor responds to commands addressed to its unique ID.

- Motor 1 (ID 1): Controls the pitch axis.
- Motor 2 (ID 2): Controls the roll axis.

The ST3215 motors use their internal position feedback and position control functions to track the commanded positions.

The ESP32 continuously updates the target positions based on the measured orientation of the cup holder.

## 7. Control and Communication

The system uses the Arduino framework with the SCServo library.

The serial communication interface is initialized as follows:

```cpp
Serial2.begin(1000000, SERIAL_8N1, 16, 17);
st.pSerial = &Serial2;
```

The MPU6050 communicates through the I2C interface using GPIO21 and GPIO22.

The two servo motors are identified using their assigned IDs and controlled through the shared serial communication interface.

The control software reads the sensor measurements, calculates the required compensation angles, and transmits the corresponding position commands to the motors.

## 8. Assembly Precautions

- Adjust and verify the LM2596 output voltage to 5V before connecting the ESP32.
- Verify compatibility with the fully charged battery voltage of 12.6V.
- Confirm the appropriate fuse rating and wire current capacity.
- Verify the physical pin assignments of the servo adapter and motors.
- Ensure that both servo motors have different communication IDs.
- Keep the positive and negative WAGO distribution connectors electrically isolated from each other.
- Maintain a common ground between the ESP32, Bus Servo Adapter, and power supply.
- Ensure that the ESP32 receives regulated 5V through the appropriate power input, not through the 3.3V pin.
- Check all power and signal connections before operating both motors simultaneously.

## 9. Hardware Validation

The ESP32, MPU6050, and ST3215 motors have undergone initial physical testing.

UART communication with the servo motors and motor position control have been demonstrated.

Both motors are controlled through a shared serial communication interface using their individual motor IDs.

Further testing is required to verify the reliability of simultaneous two-axis control, communication stability, and integrated self-leveling performance under operating conditions.
