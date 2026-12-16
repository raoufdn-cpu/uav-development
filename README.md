# UAV Control, Autopilot & Robotics Development

**TEKNOFEST | TUNGA SAYE UAV Team | 2026**

A collection of competition-related fixed-wing UAV software projects developed in C++. The work covers model predictive control (MPC), ROS 1, custom ArduPilot firmware, vision-related software integration, and Qt-based ground interfaces.

## 1. Dive and Recovery Research

### 1.1. Vector MPC — ROS 1 Application

Research into predictive flight control for a competition-style QR-code pass-through demonstration, with controlled flight recovery. The project includes a C++ control application and a Qt interface.

| File | Engineering contribution |
| --- | --- |
| `advanced_dive__mpc_vector.cpp` | ROS 1 flight-control research application using model predictive control. |
| `advanced_dive__mpc_vector_gui.cpp` | Qt interface for flight-state monitoring and application interaction. |

**Technologies:** C++, ROS 1, MAVROS, MPC, Qt.

### 1.2. KARTAL — Custom ArduPlane Flight Mode

An autopilot-level development project exploring custom flight-mode implementation inside ArduPlane. This work demonstrates experience extending embedded flight-control software and creating a complementary ground interface.

| File | Engineering contribution |
| --- | --- |
| `mode_kartal.h` | C++ declaration of the custom flight-mode class. |
| `mode_kartal.cpp` | C++ implementation of the flight mode within ArduPlane. |
| `mc_gui_kartal.cpp` | Qt and ROS 1 interface for monitoring the custom autopilot mode. |

**Technologies:** C++, ArduPilot, ArduPlane, MAVROS, ROS 1, Qt.

## 2. Tracking and Vision Software Research

### 2.1. HyperChase — Vision Integration & Graphical Interface

A competition-related software research project involving navigation and vision data. The work includes a C++ backend and a Qt interface for displaying telemetry and software status.

| File | Engineering contribution |
| --- | --- |
| `hybrid_chase_part3_best_of_both_visson.cpp` | ROS 1 C++ research backend incorporating navigation and vision-related data. |
| `hybrid_chase_part3_vision_gui.cpp` | Qt interface for observing system status and vision-related telemetry. |

**Technologies:** C++, ROS 1, MAVROS, Qt, sensor-data integration.

### 2.2. ATMACA — Custom ArduPlane Flight Mode

A separate firmware development project demonstrating familiarity with ArduPlane's flight-mode structure, C++ class design, and the interface between ROS and autopilot software.

| File | Engineering contribution |
| --- | --- |
| `mode_atmaca.h` | C++ declaration of the custom flight-mode class. |
| `mode_atmaca.cpp` | C++ implementation of the custom mode within ArduPlane. |
| `atmaca_follow_target_sender.cpp` | ROS 1 / MAVROS communication component for data exchange with the autopilot. |

**Technologies:** C++, ArduPilot, ArduPlane, ROS 1, MAVROS, MAVLink.

## Engineering Skills Demonstrated

- Model predictive control research and autonomous flight software.
- Embedded C++ development and custom autopilot firmware.
- ROS 1 application development and robotics software integration.
- MAVROS and MAVLink communication.
- Navigation and vision-related data integration.
- Qt graphical interface development and telemetry visualization.
- Simulation-oriented development and flight-safety considerations.

## Scope and Confidentiality

This portfolio describes the engineering contributions and software components at a high level. The dive-oriented research is described in the source as a QR/pass-through demonstration with controlled recovery, not physical impact.

Detailed operational guidance, configuration values, controller internals, and deployment instructions are intentionally excluded. The repository is intended to remain private because it contains competition-related work. No independently verified flight performance, physical flight-test results, or hardware validation are claimed in this document.

## Author

**Abderraouf Nettour**  
Electrical and Electronics Engineering  
TUNGA SAYE UAV Team
