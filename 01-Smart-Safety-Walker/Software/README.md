# Smart Safety Walker – Embedded Software

**Arduino Nano ESP32 | C++ | Multisensor Integration**

## 1. Software Overview

The embedded software integrates ground-drop detection, inclination measurement, wheel-speed monitoring and visual and audible warning functions.

The Arduino Nano ESP32 serves as the central processing unit, receiving sensor measurements and selecting appropriate warnings according to a priority-based control architecture.

## 2. Source Code Versions

| Version | Description | Verification Status |
|---|---|---|
| Original Project Version | Archived university project firmware | Known wheel-speed detection issues |
| Revised Project Version | December 2026 portfolio revision with improved Hall-effect processing | Physical hardware verification pending |

### Source Files

- [Original Arduino Firmware](Original-Project-Version/Walker_ESP32_MPU_ToF_Hall_MasterPowerSwitch/Walker_ESP32_MPU_ToF_Hall_MasterPowerSwitch.ino)
- [Revised Arduino Firmware](Revised-Project-Version/SmartSafetyWalker_Hall_Revised/SmartSafetyWalker_Hall_Revised.ino)

The revised firmware was reconstructed from the original source code and the corrective measures described in the final engineering report.

It is not the exact firmware version used by the team during final experimental testing.

## 3. Development Environment

- Arduino IDE
- Arduino Nano ESP32
- C/C++
- Serial Monitor: 115200 baud
- I2C communication frequency: 400 kHz

### Required Libraries

| Library | Purpose |
|---|---|
| Arduino.h | Core Arduino functionality |
| Wire.h | I2C communication |
| Adafruit_MPU6050.h | IMU communication and measurement |
| Adafruit_Sensor.h | Sensor interface |
| SparkFun_VL53L5CX_Library.h | Multizone ToF sensing |
| LiquidCrystal.h | Parallel LCD communication |
| math.h | Mathematical calculations |
| string.h | String processing |

Exact library and board-package versions used during the original project were not recorded in this documentation.

## 4. Hardware Pin Assignments

### Sensor Connections

| Component | Signal | Arduino Pin |
|---|---|---|
| MPU6050 | SDA | A4 |
| MPU6050 | SCL | A5 |
| VL53L5CX | SDA | A4 |
| VL53L5CX | SCL | A5 |
| Hall-effect sensor | Digital output | D6 |
| Buzzer driver | Control signal | D8 |
| Battery monitoring | Planned analogue input | A0 (not implemented in firmware) |

### LCD Connections

The 16x2 LCD operates in 4-bit parallel mode.

| LCD Signal | Arduino Pin |
|---|---|
| RS | D12 |
| Enable | D11 |
| DB4 | D5 |
| DB5 | D4 |
| DB6 | D3 |
| DB7 | D2 |

The Hall-effect sensor uses a falling-edge interrupt with an internal pull-up.

All GPIO connections must use voltage levels compatible with the Arduino Nano ESP32's 3.3 V logic.

The master power switch is physically connected to the power supply and does not require a software-controlled GPIO.

## 5. Software Architecture

The firmware consists of the following functional subsystems:

### Ground-Drop Detection

- VL53L5CX multizone Time-of-Flight sensing.
- Ground-plane estimation.
- Terrain elevation analysis.
- Potential and confirmed ground-drop classification.

### Inclination Monitoring

- MPU6050 accelerometer and gyroscope measurements.
- Complementary filtering.
- Startup calibration.
- Relative inclination estimation.

### Wheel-Speed Monitoring

- Interrupt-based magnetic pulse detection.
- Invalid pulse rejection.
- Wheel-speed estimation.
- Excessive-speed warning hysteresis.

### Warning Interface

- 16x2 LCD status messages.
- Hazard-specific buzzer frequencies.
- Priority-based warning selection.
- Sensor fault notifications.

### System Control Flowchart

<p align="center">
  <img src="../Electrical/software-control-flowchart.png" width="800" alt="Embedded software control flowchart">
</p>

## 6. Wheel-Speed Detection Algorithm

### Hardware Parameters

| Parameter | Value |
|---|---|
| Wheel radius | 0.095 m |
| Magnets per revolution | 4 |
| Distance per magnetic pulse | Approximately 0.1492 m |
| Minimum accepted pulse interval | 15 ms |
| Excessive-speed activation threshold | 1.0 m/s |
| Excessive-speed clearance threshold | 0.85 m/s |

### Original Implementation

The original firmware estimates wheel speed by counting magnetic pulses over approximately one-second measurement windows.

Speed is calculated from the number of detected wheel rotations, wheel circumference and elapsed measurement time.

This approach provides relatively coarse speed resolution during short measurement intervals.

### Revised Implementation

The revised firmware estimates wheel speed using the elapsed time between consecutive valid magnetic pulses.

    Distance per pulse = (2 * pi * wheel radius) / magnets per revolution

    Wheel speed = distance per pulse / pulse interval

The revised implementation introduces:

- Interval-based speed estimation.
- Exponential moving average filtering.
- Adaptive stationary detection.
- Independent wheel-speed processing.
- Improved interrupt data protection.
- Enhanced serial diagnostics.

## 7. Software Version Comparison

| Feature | Original | Revised |
|---|---|---|
| Speed estimation | Pulse counting | Pulse interval measurement |
| Speed processing interval | 1000 ms | 50 ms |
| Pulse noise rejection | 15 ms | 15 ms |
| Speed smoothing | None | Exponential moving average |
| Smoothing coefficient | Not applicable | 0.5 |
| Stationary detection | No pulses within measurement window | Adaptive pulse timeout |
| Interrupt protection | Interrupt disabling | ESP32 critical sections |
| Activation threshold | 1.0 m/s | 1.0 m/s |
| Clearance threshold | 0.85 m/s | 0.85 m/s |
| Serial diagnostics | Basic | Extended |

The revised firmware retains the original ToF processing, inclination monitoring and warning-interface implementations.

## 8. Software Timing

| Function | Configured Interval |
|---|---|
| ToF measurement frequency | 5 Hz |
| MPU6050 sampling | 20 ms |
| Wheel-speed processing (original) | 1000 ms |
| Wheel-speed processing (revised) | 50 ms |
| Warning-interface update | 150 ms |
| Hall-effect diagnostic logging (revised) | 1000 ms |

These values represent configured software intervals rather than guaranteed real-time execution deadlines.

## 9. Installation and Compilation

1. Install Arduino IDE.
2. Install the board package supporting Arduino Nano ESP32.
3. Install the required external libraries using Library Manager.
4. Open the desired Arduino sketch.
5. Select Arduino Nano ESP32 as the target board.
6. Verify the hardware connections and signal voltage levels.
7. Compile the firmware using the Verify function.
8. Connect the Arduino Nano ESP32 using USB.
9. Select the appropriate serial port.
10. Upload the firmware.
11. Open Serial Monitor at 115200 baud.

Complete compilation and physical hardware verification of the portfolio revision remain pending.

## 10. Debugging and Diagnostics

The revised firmware provides Hall-effect diagnostic information through Serial Monitor.

Example output (illustrative):

    HALL | total pulses=12 | noise rejected=0 | input=1 | period us=150000 | speed=0.995 m/s

The diagnostic interface supports investigation of:

- Missing magnetic pulses.
- Electrical noise and unstable sensor signals.
- Incorrect magnet positioning.
- Speed measurement inconsistencies.
- Excessive-speed warning activation and clearance.
- Stationary detection behaviour.

## 11. Known Limitations

- The revised firmware has not been verified on the original physical prototype.
- Original experimental results belong to the team's tested firmware version.
- Battery-voltage monitoring is not implemented in either archived sketch.
- Automatic braking is not implemented.
- Higher-priority hazard warnings can override wheel-speed warnings.
- Additional dynamic testing is required before practical deployment.

This firmware is intended for engineering development and prototype evaluation only. It is not a validated mobility safety system.

## 12. Contributions and Attribution

The original firmware was developed collaboratively as part of ELEN30013 Electronic System Implementation at the University of Melbourne.

My individual responsibilities primarily involved electrical hardware, power distribution, warning-interface integration, system assembly, troubleshooting and technical documentation.

The December 2026 firmware revision was prepared with AI-assisted software development, based on the original team firmware and documented engineering findings.

Original collaborative contributions are acknowledged and preserved.

---

[Return to Smart Safety Walker Project](../README.md)
