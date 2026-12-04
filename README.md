# Hacksprint-Project-Smart-Safety-Vest

**Beyond Visibility – Intelligent Awareness for Firefighter Safety**

## Overview

Pro Sight AI is a wearable firefighter safety-assistance system designed to improve situational awareness during rescue operations in smoke-filled and low-visibility environments.

The system combines 60–64 GHz mmWave radar, motion sensing, infrared temperature measurement, and environmental monitoring with an ESP32-S3 controller. It aims to identify potential human presence, monitor firefighter movement, detect possible fall events, and provide timely alerts through audio, visual, and haptic feedback.

The system follows an edge-processing approach, enabling local sensor-data processing without depending on cloud connectivity for its core functions.

## Problem Statement

Firefighters operating in smoke-filled buildings and low-visibility environments face difficulties in:

- Identifying potential human presence during rescue operations.
- Monitoring their own movement and possible fall events.
- Observing environmental conditions.
- Receiving clear alerts while working in noisy and hazardous environments.

Pro Sight AI aims to address these challenges through an integrated wearable sensing and alert platform.

## Project Objectives

- Develop a wearable safety-assistance system for firefighters.
- Explore mmWave radar-based human detection in low-visibility environments.
- Monitor firefighter movement and possible fall events using an IMU.
- Monitor temperature, CO₂ concentration, and humidity.
- Provide audio, visual, and directional vibration alerts.
- Process sensor information locally using an ESP32-S3.
- Explore Wi-Fi-based monitoring and status visualization.

## System Architecture

**Sense → Understand → Decide → Alert**

1. **Sense:** Acquire radar, motion, temperature, and environmental sensor data.
2. **Understand:** Process and interpret sensor information locally.
3. **Decide:** Evaluate detection results and configured warning conditions.
4. **Alert:** Provide feedback through the OLED display, audio announcements, and haptic vibration.

## Hardware Components

| Component | Purpose |
|---|---|
| ESP32-S3 | Main controller and edge processing |
| TI IWR6843AOPEVM | 60–64 GHz mmWave radar |
| MPU6050 | Motion and fall monitoring |
| MLX90614 | Infrared temperature measurement |
| Sensirion SCD41 | CO₂, temperature, and humidity monitoring |
| SSD1306 OLED | Local information display |
| DFPlayer Mini | Audio alert output |
| C10-100 LRA motors (3) | Haptic feedback |
| DRV2605L drivers (3) | Haptic motor control |
| TCA9548A | I²C multiplexer for haptic drivers |

*The component list represents the selected hardware architecture. Physical integration and validation are ongoing.*

## Technology Stack

- **Controller:** ESP32-S3
- **Programming:** Embedded C/C++
- **Radar:** TI mmWave sensing technology
- **Communication:** I²C, UART, USB host interface (radar compatibility under evaluation), Wi-Fi
- **Display:** SSD1306 OLED
- **Alert systems:** Audio and LRA-based haptic feedback
- **Processing:** Local edge processing

## Key Features

- mmWave radar-based human detection.
- IMU-assisted movement and possible fall monitoring.
- Infrared temperature measurement.
- CO₂ and humidity monitoring.
- OLED-based status visualization.
- Audio warning and announcement system.
- Three-motor directional haptic alert architecture.
- Local processing without cloud dependency for core functions.
- Planned Wi-Fi-based monitoring dashboard.

## Development Status

| Subsystem | Current Status |
|---|---|
| Project architecture | Defined |
| ESP32-S3 controller selection | Selected |
| Radar integration | Under development; USB compatibility being evaluated |
| Motion monitoring | Integration and validation in progress |
| Environmental sensing | Selected for integration |
| OLED and audio alerts | Planned for system integration and testing |
| Three-motor haptic system | Architecture selected; integration pending |
| Custom PCB | Design not yet started |
| Wearable enclosure | Under development |
| Wi-Fi dashboard | Planned |
| Full system validation | Pending |

## Future Development

- Complete radar-to-controller communication.
- Integrate and validate all sensing modules.
- Develop the custom PCB.
- Implement and test directional haptic alert patterns.
- Improve wearable packaging and ergonomics.
- Develop the Wi-Fi monitoring dashboard.
- Conduct controlled human-detection, motion-monitoring, and endurance tests.
- Evaluate the prototype for further safety testing and certification requirements.

## Project Vision

To develop a compact, modular, and scalable wearable safety-assistance platform that helps firefighters improve situational awareness and make better-informed decisions during challenging rescue operations.

## Safety Disclaimer

Pro Sight AI is a developing engineering prototype. It is intended as a supplementary safety-assistance system and is not a certified firefighter protective equipment system. It does not replace approved PPE, certified gas detection equipment, or established fire-rescue procedures.
