# Interactive Mechanical Tortoise

[Back to Engineering Portfolio](../README.md)

**University of Melbourne | MCEN30021 Mechanical Systems Design | 2026 | Team 27**

## Project overview

A four-person university engineering team designed, manufactured and demonstrated a bio-inspired interactive mechanical tortoise in response to an exhibition design brief for Melbourne Zoo. The system combines a retractable head, a four-leg stationary sweeping gait, an Arduino-based controller and light-responsive behaviour.

The objective was to demonstrate two independent motion-conversion mechanisms, electronic interactivity, efficient steady-state operation and practical manufacture within an exhibition-sized enclosure.

<p align="center">
  <img src="images/prototype-overview.jpg" alt="Physical tortoise prototype with shell, retractable head and laser-cut leg assembly" width="395">
  <img src="images/prototype-electronics.jpg" alt="Prototype during demonstration with breadboard and Arduino Uno visible" width="316">
</p>

*Prototype demonstration stills: assembled mechanical system and external electronics during testing.*

## Individual contributions

- Collaborated on the electronic circuit and breadboard development.
- Helped develop and troubleshoot the Arduino head-motion code with teammates.
- Laser-cut the MDF legs and feet.
- Collaborated on assembly of the rack-and-pinion head mechanism and body subassembly.
- Participated in team integration and troubleshooting of the mechanical and electronic systems.

The mechanical CAD design, component manufacture, code development and final assembly were shared team efforts. My contribution focused on circuit development, Arduino troubleshooting, laser cutting and collaborative assembly rather than sole ownership of the mechanical design.

## Mechanical architecture

| Subsystem | Team design |
|---|---|
| Head motion | SG90 servo driving a rack-and-pinion mechanism |
| Leg motion | M260 DC motor driving a 256:1 compound bevel/spur gear train and Scotch-yoke mechanism |
| Degrees of freedom | Two independently actuated mechanisms |
| Structure | Laser-cut 3 mm MDF and 3D-printed PLA |
| Assembly | Reversible fasteners, press-fit bushings and mechanical linkages |

<p align="center">
  <img src="images/cad-exploded.jpeg" alt="Team CAD exploded view of mechanical tortoise" width="380">
  <img src="images/cad-assembly.jpeg" alt="Team CAD view of assembled mechanical tortoise" width="380">
</p>

*Team CAD views from the final project report, showing the mechanical assembly and component arrangement. The views represent the documented design; the demonstration used external USB power and breadboard electronics.*

An earlier rack-and-pinion prototype used an acrylic gear train and spacers. The final design was refined to a simpler rack-and-pinion head mechanism.

<p align="center">
  <img src="images/rack-pinion-iteration.jpeg" alt="Earlier acrylic rack and pinion mechanism during prototyping" width="420">
</p>

*Earlier team head-mechanism iteration, included to illustrate prototype development.*

## Electronics and embedded control

| Arduino interface | Function |
|---|---|
| A0 | LDR voltage-divider input |
| D2 | Digital manual override input |
| D4 | Master-control switch input |
| D9 | SG90 head servo command |
| D11 | PWM command to the transistor-switched M260 DC leg motor |
| 5 V / GND | Control circuit supply and common reference |

The controller prioritises the master-control switch, then manual override, then light sensing. Separate wake/sleep thresholds (380 and 250 ADC counts) and a 200 ms confirmation period reduce excessive switching due to brief light changes. The servo moves incrementally; the leg motor starts only when the head reaches its commanded extended position. The leg motor stops when the awake state is cleared.

<p align="center">
  <img src="images/circuit-diagram.jpeg" alt="Team Tinkercad diagram with Arduino, sensor, switches, servo and DC motor driver" width="620">
</p>

*Team circuitry figure from the final report, retained as historical prototype documentation rather than a validated production schematic.*

<p align="center">
  <img src="images/control-flowchart.png" alt="Team control flowchart showing master control, override, light sensing and coordinated actuator operation" width="500">
</p>

*Team control flowchart from the final report.*

### Firmware

[MechanicalTortoise.ino](firmware/MechanicalTortoise/MechanicalTortoise.ino)

The sketch is the original team firmware copied from the project discussion and compared against Appendix 8.1 of the final report. All code and comment tokens match the submitted report; only whitespace and formatting were normalised. The repository preserves the original behaviour without new feature changes.

- Board: Arduino Uno R3
- Library: Arduino Servo
- Serial monitor: 9600 baud

The source has been checked against the report, but has not been newly compiled, flashed or hardware-tested as part of this portfolio upload.

## Team-reported verification

| Metric | Team result | Target |
|---|---|---|
| Light-step detection | 20/20 detections (100%) | 95% detection success |
| Steady-state power | 0.818 W (calculated from branch measurements and assumed baseline loads) | 2.5 W maximum |
| Demonstration endurance | More than 5 minutes of continuous operation without mechanical failure | 5 minutes |
| Outer dimensions | 220 × 110 × 110 mm, head extended | 380 × 380 × 285 mm |
| Motion conversion | Two independent degrees of freedom | At least two |

The power value is a combined steady-state estimate rather than a direct measurement of total transient or peak input power. The reported detection count does not establish end-to-end head movement within one second; the programmed full servo stroke is approximately 5.34 seconds.

### Final prototype limitations

- The leg mechanism produced an in-place sweeping gait rather than sustained forward locomotion.
- The team recorded partially met requirements for permanent gear identification and schedule conformance.
- The breadboard and external wiring were retained for demonstration rather than packaged into a finished production enclosure.

## Skills demonstrated

Embedded systems integration · Analogue and digital input handling · Arduino programming and debugging · PWM motor control · Prototype electronics · Laser cutting · Mechanical assembly · Team integration

## Attribution and documentation

This is a collaborative university project by **Team 27**, consisting of The Bach Nguyen and three teammates. The CAD views, mechanism-iteration photograph, Tinkercad circuit, flowchart and original Arduino sketch are credited to the team; they are not solely my work. The two physical prototype images are stills extracted from the demonstration video. Individual teammate names, student IDs, signatures and the full academic report are intentionally omitted for privacy. Selected figures and firmware are included with the portfolio owner's permission; no third-party or open-source licence is implied.
