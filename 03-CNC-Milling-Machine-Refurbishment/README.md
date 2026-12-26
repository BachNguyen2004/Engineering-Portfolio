# CNC Milling Machine Refurbishment

[Back to Engineering Portfolio](../README.md)

**Industrial internship | Vietnam CAD/CAM Technology Co., Ltd. | December 2024 – February 2025**

## Project overview

During my second engineering internship, I supported the electrical refurbishment of one industrial CNC milling machine. The work involved interpreting existing electrical drawings, diagnosing electrical faults, replacing components and reconnecting wiring in collaboration with experienced technicians.

My hands-on contribution focused primarily on the upper electrical cabinet area above the three servo drives.

| Area | Details |
|---|---|
| Application | CNC milling machine electrical refurbishment |
| Role | Electrical engineering intern |
| Main contribution | Electrical fault diagnosis, component replacement and cabinet wiring |
| Tools and systems | Multimeter, electrical schematics, CNC control hardware |
| Work environment | Industrial workshop, with technician guidance |

<p align="center">
  <img src="images/cabinet-overview.webp" alt="Open CNC milling machine electrical cabinet during refurbishment" width="420">
</p>

*Figure 1. Overall cabinet during refurbishment, showing protection and switching components, terminal blocks, servo drives and control electronics.*

## Individual responsibilities

- Interpreted existing electrical wiring diagrams to identify component connections and trace circuits.
- Used a multimeter and assisted technicians in diagnosing damaged or faulty electrical components.
- Replaced electrical components and reconnected wiring with guidance from technicians, checking replacement specifications against the existing equipment.
- Worked primarily on the upper cabinet section, above the three servo drives.
- Studied the CENTROID OAK CNC controller and its electrical connection drawings, including the 24 V DC supply and emergency-stop interfaces.
- Observed staged power-up and controller function checks performed by technicians after repair work.

## Electrical cabinet and documented control architecture

The supplied CNC retrofit drawing set identifies a three-axis milling control system built around a CENTROID OAK controller. The table describes the documented design and provides technical context for my cabinet refurbishment work; it is not a list of components I personally installed or replaced.

| Subsystem | Documented hardware and function |
|---|---|
| CNC controller | CENTROID OAK (LC4D); receives machine inputs and coordinates motion and control outputs |
| Operator interface | CNC console / PC with an Ethernet connection to the OAK controller |
| Axis motion | Delta ASDA-A2 servo drives for X, Y and Z axes, with motor encoder feedback |
| Spindle | Variable-frequency drive (VFD), with a 0–10 V analogue speed command and status signals |
| I/O expansion | PLCADD1616 module for additional machine input and output signals |
| Machine inputs | Emergency-stop status and positive/negative axis travel limits |
| Auxiliary subsystems | Carousel automatic tool changer, tool-clamp sensors, lubrication and coolant circuits |
| Power and distribution | Three-phase power distribution, transformers, circuit protection, contactors, terminal blocks and a 24 V DC controller supply |

### Functional system overview

```mermaid
flowchart TD
    PC["CNC console / PC"] <-->|Ethernet| OAK["CENTROID OAK controller"]
    OAK <-->|Motion and feedback signals| AX["Delta ASDA-A2 drives: X / Y / Z"]
    AX <--> MOT["Axis motors and encoders"]
    OAK <-->|Speed command and status| VFD["Spindle VFD"]
    VFD --> SP["Spindle motor"]
    OAK <-->|I/O expansion| PLC["PLCADD1616"]
    PLC <--> ATC["Tool changer and related sensors"]
    OAK --- INPUT["Emergency-stop status and travel-limit inputs"]
    OAK --- AUX["Auxiliary control circuits"]
```

*Figure: High-level functional interpretation of the supplied drawings, not a wiring diagram, safety circuit or verified as-built configuration.*

The power drawings identify three-phase distribution and lower-voltage control supplies. The exact installed machine supply voltage is not asserted because an as-built drawing or nameplate has not been verified. The 24 V DC OAK supply and 0–10 V spindle command refer to documented control interfaces, not measurements I performed.

<p align="center">
  <img src="images/cabinet-work-area.webp" alt="CNC cabinet upper and middle section, showing switching components and three servo drives" width="680">
</p>

*Figure 2. Upper and middle cabinet area. My work focused on the wiring and components located above the three servo drives.*

<p align="center">
  <img src="images/controller-and-drive-area.webp" alt="Lower control electronics, terminal wiring and servo drives in the milling machine cabinet" width="680">
</p>

*Figure 3. Lower cabinet area, shown for system context rather than as an assertion of individual work on the control boards or servo drives.*

## Testing and scope

Electrical repairs were followed by staged checks as part of the workshop team's process. Experienced technicians performed the machine operational checks; I observed these checks and asked questions to understand how the controller and machine functions were verified.

My contribution was electrical refurbishment and troubleshooting support. I did not independently design the cabinet, configure the servo drives or VFDs, conduct full machine commissioning, or perform formal acceptance testing. The component models above are identified from the technical drawings; exact replaced part numbers, original fault records and final machine performance results are not documented here.

## Skills demonstrated

- Electrical schematic interpretation and circuit tracing
- Multimeter-based electrical diagnostics
- Component replacement and wiring
- Industrial control hardware familiarity
- Technical specification awareness
- Collaborative troubleshooting in a workshop environment

## Documentation

Photographs are from my internship and are shared with permission. The technical overview is a high-level interpretation of the supplied company wiring drawings and CENTROID Oak CNC Controller Installation Manual (V12, 26 January 2024). Original company documents and detailed wiring information are not reproduced in this portfolio.
