# Smart Safety Walker

**Embedded Systems | Assistive Technology | Electronic Engineering**

University of Melbourne — ELEN30013 Electronic System Implementation  
Semester 2, 2026 | Three-member engineering team

<p align="center">
  <img src="Images/complete-prototype.jpg" width="320" alt="Smart Safety Walker front view">
  <img src="Images/prototype-side-view.jpg" width="320" alt="Smart Safety Walker side view">
</p>

<p align="center">
  <em>Smart Safety Walker prototype – front and side views showing the physical integration of electronic subsystems onto a conventional wheeled walker.</em>
</p>


## 1. Project Overview

The Smart Safety Walker is an attachable electronic monitoring and warning system designed to improve the safety of conventional wheeled walkers for elderly users and individuals with reduced mobility.

The prototype integrates multiple sensors to identify potentially hazardous conditions and provides visual and audible warnings without modifying the existing mechanical braking system.

### Core Functions

- Ground-drop and edge detection.
- Uphill and downhill inclination monitoring.
- Wheel-speed measurement and excessive-speed warnings.
- Visual and audible hazard notifications.
- Sensor fault monitoring.
- Portable battery-powered operation.

## 2. My Responsibilities

My primary responsibilities focused on electrical subsystem design,
hardware implementation, electrical wiring and system integration.

- Designed and implemented the portable power supply and power distribution circuitry.
- Designed the battery-voltage monitoring circuit using a resistive voltage divider.
- Contributed to MPU6050 inclination sensing and slope-warning system integration.
- Integrated the 16x2 LCD and buzzer warning interfaces.
- Responsible for electrical wiring, circuit assembly and hardware connections across the prototype.
- Contributed to system integration and electrical troubleshooting.
- Produced system architecture diagrams, circuit diagrams and control flowcharts.
- Contributed extensively to technical documentation.
- Identified opportunities to improve wiring reliability, cable management and hardware packaging for future product development.


## 3. System Architecture

<p align="center">
  <img src="Electrical/system-architecture.png" width="750" alt="Smart Safety Walker system architecture">
</p>

<p align="center">
  <em>Overall system architecture illustrating power distribution, sensor inputs, central processing and warning outputs.</em>
</p>

The system uses an Arduino Nano ESP32 as its central controller, integrating three sensing subsystems with a common warning interface.

| Subsystem | Component | Function |
|---|---|---|
| Microcontroller | Arduino Nano ESP32 | Central processing and system control |
| Ground detection | VL53L5CX ToF sensor | Multizone ground-drop detection |
| Inclination monitoring | MPU6050 IMU | Slope-angle measurement |
| Speed monitoring | Hall-effect sensor | Wheel rotation and speed measurement |
| Power regulation | DC-DC buck converter | Regulated 5 V supply |
| Battery monitoring | Resistive voltage divider | Battery-voltage measurement circuit |
| Visual interface | 16x2 LCD | Hazard and system status messages |
| Audible interface | Buzzer | Hazard-specific warning signals |

### Electrical Schematic Documentation

A complete electrical schematic was developed using
KiCad to retrospectively document the seven electrical
subsystems of the Smart Safety Walker prototype.

The schematic includes power distribution, battery
monitoring, microcontroller connections, sensor
interfaces and visual and audible warning circuits.

**Design Files:**

- [Electrical Schematic (PDF)](Electrical/Smart-Safety-Walker-Electrical-Schematic.pdf)
- [Editable KiCad Project Files](Electrical/KiCad/)

Reconstructed circuits and unverified component values
are identified within the schematic. Further hardware
verification is required before practical deployment.

## 4. Electrical System Design

### Power Supply

<p align="center">
  <img src="Electrical/power-distribution.png" width="850" alt="Power distribution and battery monitoring circuit">
</p>

<p align="center">
  <em>Power distribution and battery-voltage monitoring circuit incorporating DC-DC voltage regulation and an ADC voltage divider.</em>
</p>


The prototype uses six 1.5 V alkaline batteries connected in series, providing a nominal 9 V supply.

A DC-DC buck converter regulates the battery voltage to approximately 5 V, supplying the Arduino Nano ESP32 and associated electronic components.

The system incorporates:

- Master power switch.
- Regulated 5 V and 3.3 V power distribution.
- Common electrical ground.
- Battery-voltage monitoring circuitry.

### Battery Voltage Monitoring

A resistive voltage divider was designed using:

- R1 = 30 kOhm
- R2 = 10 kOhm
- Nominal battery voltage = 9 V
- Nominal ADC input voltage = 2.25 V

This circuit reduces the battery voltage to one-quarter of its original value for measurement through the ESP32 analogue input.

The battery-monitoring circuit was developed, although the complete low-battery warning functionality was not verified in the final prototype.

### Warning Interface

The LCD and buzzer provide different warnings depending on the detected hazard.

| Condition | LCD Message | Buzzer |
|---|---|---|
| Normal operation | SYSTEM NORMAL | Off |
| Confirmed ground drop | EDGE DETECTED! | 1800 Hz |
| Excessive speed | EXCESSIVE SPEED! | 1600 Hz |
| Excessive inclination | SLOPE WARNING | 1000 Hz |
| Possible ground drop | POSSIBLE EDGE! | Off |
| Sensor fault | SENSOR FAULT | 1500 Hz |

The LCD uses a 4-bit parallel interface to reduce GPIO requirements.

### Physical Hardware Implementation

#### Under-seat Electronics

<p align="center">
  <img src="Images/underseat_electronics.jpg" width="600" alt="Under-seat electronics">
</p>

The main electronic assembly was installed underneath the walker's seat, housing the portable battery supply, power distribution circuitry, microcontroller and sensor connections.

#### Visual and Audible Warning Interface

<p align="center">
  <img src="Images/warning_interface.jpg" width="400" alt="LCD and buzzer warning interface">
</p>

The handlebar-mounted LCD and buzzer provide visual and audible warnings within the user's accessible viewing area.

#### Time-of-Flight Sensor Mounting

<p align="center">
  <img src="Images/tof-sensor-mount.jpg" width="400" alt="Time-of-Flight sensor mounting">
</p>

The front-mounted VL53L5CX Time-of-Flight sensor is positioned to monitor the ground ahead and identify potential changes in terrain elevation.

The hardware shown represents a functional breadboard-based engineering prototype. Improved cable management, secure connectors and PCB integration are potential future improvements.


## 5. Hardware and Software Integration

<p align="center">
  <img src="Electrical/software-control-flowchart.png" width="850" alt="Embedded software control flowchart">
</p>

<p align="center">
  <em>Embedded system control flowchart illustrating sensor initialization, time-based sampling, fault monitoring and priority-based warning selection.</em>
</p>


The system integrates multiple sensing and processing functions through:

- I2C communication.
- Analogue-to-digital conversion.
- Digital GPIO interfaces.
- Interrupt-based wheel-speed measurement.
- Time-based sensor sampling.
- Priority-based warning selection.

Individual sensor-processing algorithms were developed collaboratively across the engineering team, with my main focus on electrical hardware, power distribution and warning-system integration.

### Source Code and Software Documentation

The original and revised Arduino firmware are available in the software directory.

- [Embedded Software Documentation](Software/README.md)
- [Original Project Firmware](Software/Original-Project-Version/Walker_ESP32_MPU_ToF_Hall_MasterPowerSwitch/Walker_ESP32_MPU_ToF_Hall_MasterPowerSwitch.ino)
- [Revised Project Firmware](Software/Revised-Project-Version/SmartSafetyWalker_Hall_Revised/SmartSafetyWalker_Hall_Revised.ino)

Detailed documentation includes library dependencies, hardware pin assignments, software architecture, speed detection algorithms and version comparisons.


## 6. Experimental Results

The following results were achieved collectively by the project team.

| Performance Metric | Design Target | Experimental Result |
|---|---|---|
| Minimum detectable ground drop | 10 cm | 10 cm |
| Ground-drop detection success | 90% | 89.5% (17/19 trials) |
| Ground-drop detection range | 1 m | Approximately 0.65 m |
| Inclination measurement error | Within +/- 2 degrees | 0.29 degrees average |
| Maximum inclination error | Within +/- 2 degrees | 1.26 degrees |
| Operating time | At least 2 hours | 2 hours 5 minutes |
| Speed warning | 1 m/s | Verified at reduced 0.5 m/s threshold |
| Warning response time | 200 ms | 198.5 ms average internal delay; full response not verified |

Operating time was evaluated under stationary test conditions.

### Inclination Measurement Accuracy

<p align="center">
  <img src="Testing/inclination-accuracy.png" width="650" alt="IMU inclination measurement accuracy">
</p>

The MPU6050 inclination sensing subsystem was evaluated across 12 trials at angles of 0, 5, 10 and 15 degrees.

- Average inclination error: 0.29 degrees.
- Maximum inclination error: 1.26 degrees.
- Design requirement: within +/- 2 degrees.

The subsystem satisfied the inclination accuracy requirement under static testing conditions.

### Wheel-Speed and Distance Measurement

<p align="center">
  <img src="Testing/wheel-distance-accuracy.png" width="650" alt="Hall-effect wheel distance measurement results">
</p>

The Hall-effect sensing subsystem was evaluated using repeated measurements along a 3-metre reference path.

- Number of trials: 15.
- Average measured distance: 3.054 m.
- Mean absolute percentage error: 4.41%.

### Time-of-Flight Sensor Reliability

<p align="center">
  <img src="Testing/tof-valid-reading-rates.png" width="600" alt="ToF sensing zone measurement reliability">
</p>

The VL53L5CX sensor was evaluated across three test runs to determine the reliability of distance measurements from its multizone sensing array.

The nearest four sensing columns demonstrated valid-reading rates above 99.5%, while the more distant columns exhibited reduced measurement reliability.

Ground-drop detection achieved 17 successful detections across 19 trials, corresponding to a success rate of 89.5%.

### Supporting Experimental Evidence

Additional testing records are available below:

- [Design requirements verification](Testing/requirements-verification.png)
- [Ground-drop detection test records](Testing/ground-drop-test-records.png)
- [Internal warning response measurements](Testing/warning-response-records.png)
- [Speed warning test records](Testing/speed-warning-records.png)
- [Wheel distance measurement records](Testing/wheel-distance-test-records.png)

All experimental results represent collaborative team achievements obtained under controlled prototype testing conditions.


## 7. Engineering Challenges and Limitations

The development process identified several engineering challenges:

- Integrating sensors with different sampling frequencies.
- Maintaining reliable electrical connections during movement.
- Reduced ToF measurement reliability at longer distances.
- Balancing detection reliability with warning response time.
- Mechanical limitations of the proposed automatic braking system.

Automatic braking was excluded from the final prototype following unsuccessful actuator implementation.

The prototype demonstrated the feasibility of the proposed monitoring system but requires further development and verification before practical deployment.

### 7.1 Wheel-Speed Detection and Post-Demonstration Debugging

During the original project demonstration, the Hall-effect
wheel-speed measurement did not operate as intended.

The team identified a suspected issue involving stationary
detection logic, which prevented speed measurements from
updating correctly during short periods of movement.

Following the demonstration, the team revised the software
to continuously monitor wheel rotations, reject invalid
magnetic pulses and smooth speed measurements.

Subsequent experimental testing demonstrated:

- Functional wheel-speed measurement.
- A mean absolute distance measurement error of 4.41%.
- Successful excessive-speed warning activation across
  three trials using a reduced threshold of 0.5 m/s.

A further software revision was prepared in December 2026
for portfolio development, introducing interval-based speed
estimation, speed smoothing, adaptive stop detection and
improved serial diagnostics.

This portfolio revision has undergone simulated testing of
the speed-processing logic but has not been verified on
the original physical prototype.

The original experimental results remain associated with
the university team's tested software version.

## 8. Future Improvements

### 8.1 Electrical and Electronic System Development

- Develop a custom PCB to replace breadboard circuitry.
- Implement and verify battery-voltage monitoring and low-battery warnings.
- Verify sensor interfaces and electrical signal integrity.

### 8.2 Product Integration and Wiring Optimisation

The original prototype utilised breadboards and jumper
wires to facilitate rapid development, testing and
electrical troubleshooting.

A future product-oriented design would incorporate:

- Secure electrical connectors and organised wiring harnesses.
- Concealed or protected cable routing along the walker frame.
- Strain relief to prevent accidental disconnection.
- Compact protective enclosures for electronic components.
- Improved accessibility for maintenance and battery replacement.
- Modular hardware design to simplify component replacement.

### 8.3 System Performance and Reliability

- Improve ground-drop detection range and reliability.
- Verify the revised wheel-speed detection firmware on physical hardware.
- Conduct further dynamic testing under realistic operating conditions.
- Verify complete hazard detection and warning response times.
- Conduct further electrical and mechanical reliability testing.

These improvements aim to transition the existing
functional prototype towards a more reliable,
maintainable and manufacturable product design.

Further safety validation would be required before
practical deployment.


## 9. Technical Skills Demonstrated

- Embedded electronic systems.
- Electrical circuit design.
- DC-DC voltage regulation.
- Battery-voltage monitoring.
- Arduino Nano ESP32.
- Sensor and hardware integration.
- Electrical wiring and troubleshooting.
- Human-machine interfaces.
- System architecture and technical documentation.
- Engineering verification and testing.

## 10. Team and Academic Context

This project was developed as part of ELEN30013 Electronic System Implementation at the University of Melbourne.

This three-member team consisted of The Bach Nguyen and two teammates. The prototype, original firmware and experimental results represent collaborative team achievements. My individual responsibilities are distinguished throughout this portfolio. Teammate names and other identifying details are omitted from this README for privacy.

---

[Return to Engineering Portfolio](../README.md)

