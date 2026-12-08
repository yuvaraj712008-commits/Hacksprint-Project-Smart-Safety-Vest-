# Hacksprint-Project-Smart-Safety-Vest

**Beyond Visibility – Intelligent Awareness for Firefighter Safety**


## Problem Statement
Firefighters working in smoke-filled buildings and low-visibility environments face difficulties in locating potential survivors, monitoring their own physical movement, and understanding surrounding environmental conditions. Smoke can severely restrict visibility, making visual identification of people and obstacles difficult during rescue operations. Firefighters also need to remain aware of possible fall events and changes in environmental conditions while carrying out rescue activities. Relying on separate monitoring devices can make it difficult to obtain and interpret all this information together. Safety Vest aims to address these challenges through an integrated wearable safety-assistance system that provides sensor-based information and alerts to support firefighter situational awareness.

## Description
Smart safety vest designed to assist firefighters during rescue operations in smoke-filled and low-visibility environments. The system integrates a TI IWR6843AOPEVM 60–64 GHz mm Wave radar for human detection, an MPU6050 motion sensor for movement and possible fall monitoring, an MLX90614 infrared temperature sensor, and a Sensirion SCD41 sensor for CO₂ concentration, temperature, and humidity monitoring. An ESP32-S3 acts as the main controller and is intended to process sensor information locally without depending on cloud connectivity for core operations. Based on the interpreted sensor data, the system is designed to provide information through an OLED display, audio announcements, and vibration-based alerts. A Wi-Fi-based dashboard is also planned for monitoring system status. The project follows the working concept Sense → Understand → Decide → Alert, bringing multiple sensing and alert functions together in a wearable platform.

## Key Features
- **mmWave Human Detection:** Uses TI IWR6843AOPEVM radar technology to identify potential human presence in low-visibility environments.
- **Motion Monitoring:** Uses the MPU6050 accelerometer and gyroscope to monitor firefighter movement and identify possible fall events.
- **Temperature Monitoring:** Uses the MLX90614 infrared sensor for non-contact surface temperature measurement.
- **Environmental Monitoring:** Uses the SCD41 sensor to monitor CO₂ concentration, temperature, and humidity.
- **Audio Alerts:** Provides spoken announcements and warning messages through an audio output module.
- **Haptic Feedback:** Uses a proposed three-motor LRA arrangement to provide directional and general vibration alerts.
- **OLED Display:** Presents relevant sensor readings and system status locally.
- **Edge Processing:** Uses the ESP32-S3 for local sensor-data processing, reducing dependence on cloud connectivity for core functions.

## Technologies Used
- **Embedded Controller:** ESP32-S3
- **Programming Language:** Embedded C/C++
- **Radar Technology:** TI IWR6843AOPEVM 60–64 GHz mmWave radar
- **Motion Sensing:** MPU6050
- **Infrared Temperature Sensing:** MLX90614
- **Environmental Sensing:** Sensirion SCD41
- **Display Technology:** SSD1306 OLED
- **Audio Output:** DFPlayer Mini
- **Haptic Feedback:** C10-100 LRA motors and DRV2605L haptic drivers
- **I²C Multiplexing:** TCA9548A
- **Communication Interfaces:** I²C, UART, USB host interface (radar compatibility under evaluation), and Wi-Fi

## Tools Used
- Git and GitHub – Version control and project documentation
- Arduino IDE / ESP-IDF – Embedded firmware development
- Visual Studio Code – Code editing
- Serial Monitor – Debugging and monitoring controller output
- Digital Multimeter – Electrical connection and voltage checks
- TI mmWave development tools – Radar configuration and testing

## Team Members

| Name | Roll Number | Role |
|---|---|---|
| YUVARAJ P | 7376251EC352 | Team Lead, System Architecture & Integration |
| SUJITH KRISHNA R | 7376251EC324 | Embedded Firmware Development |
| KALAISELVI P | 7376251EC194 | Sensor Integration & Testing |
| BALA SANDHIYA V | 7376251EC120 | Hardware Design & Circuit Integration |
| LOGESH P | 7376251EC217 | Radar Integration & Signal Processing |
| KISHORE R B | 7376251EC210 | Documentation, Validation & Presentation |

## How to Run
To be added.

Development and testing instructions will be documented after the ESP32-S3 controller, radar communication, sensors, and alert modules are fully integrated and validated.

## Safety Disclaimer

Smart Safety Vest is a developing engineering prototype. It is intended as a supplementary safety-assistance system and is not a certified firefighter protective equipment system. It does not replace approved PPE, certified gas detection equipment, or established fire-rescue procedures.
