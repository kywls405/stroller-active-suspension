# IMU-Based Active Stroller Suspension

An in-progress capstone project exploring vibration reduction and platform attitude stabilization for a stroller-scale mobility testbed. The system combines passive spring-damper elements with IMU feedback and actuator-based correction.

> **Status:** In development, May-September 2026. This repository currently defines the public project structure; implementation and experiment results will be added as they are completed.

## Objective

Build a dummy-load experimental platform that measures and reduces pitch, roll, and vertical vibration over uneven surfaces. The project is intended to evaluate the engineering feasibility of active suspension control, not to serve as a production infant-transport product.

## Planned system

```mermaid
flowchart LR
    IMU["IMU acceleration and angular rate"] --> MCU["Arduino real-time controller"]
    MCU --> FILTER["Low-pass and complementary filters"]
    FILTER --> CONTROL["Attitude and vibration control"]
    CONTROL --> SERVOS["Four suspension servos"]
    CONTROL --> LINEAR["Z-axis linear actuator"]
    MCU --> PI["Raspberry Pi data logger"]
    PI --> ANALYSIS["MATLAB/Simulink analysis"]
```

The four suspension actuators are planned to correct pitch and roll, while the central linear actuator assists slower vertical-height compensation. Real-time control and safety limits remain on the microcontroller; the Raspberry Pi records experiment data for offline analysis.

## My role

Control software and electronic systems development:

- IMU acquisition, filtering, and roll/pitch estimation
- Feedback-control and actuator-command logic
- Microcontroller, actuator-driver, and logging integration
- Passive-versus-active vibration experiment workflow
- MATLAB/Simulink-based analysis and controller tuning

## Evaluation plan

Passive and active configurations will be compared using:

- vertical-acceleration RMS and peak acceleration;
- pitch and roll excursions;
- settling time after a disturbance;
- frequency-domain vibration magnitude;
- actuator commands and response limits.

Results will only be reported after measurements are available.

## Repository layout

```text
.
|-- firmware/    Microcontroller sensing and control
|-- logging/     Raspberry Pi serial acquisition
|-- analysis/    Experiment processing and metrics
|-- simulation/  Dynamic model and controller studies
`-- docs/        Hardware, protocol, and test documentation
```

Project source files will be added incrementally as each subsystem becomes ready for public release.
