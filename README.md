# UAV Non-GPS Control System

An ESP32-based UAV control system designed for navigation and flight control without relying on GPS.

## Features
- PID-based flight control.
- Sensor integration: GY-87, PMW3901, VL53L1X and compass.
- Wi-Fi communication for remote control.
- UDP command handling for ARM/DISARM and PID configuration.
- Modular sensor and control architecture.

## Project Structure

```text
DroneProject/
├── include/
├── lib/
│   ├── PIDController/
│   ├── SensorCompass/
│   ├── SensorPMW3901/
│   ├── SensorVL53L1X/
│   └── SensorsGY87/
├── src/
│   └── main.cpp
├── test/
└── platformio.ini
```

## Development Environment
- PlatformIO
- Visual Studio Code
- Arduino Framework
- ESP32

## Getting Started
1. Clone this repository.
2. Open the project in VS Code with PlatformIO installed.
3. Configure the hardware and communication settings.
4. Build and upload the firmware to the ESP32.

## Project Goal

To develop and integrate a modular UAV control platform that supports flight control and navigation using onboard sensors without depending on GPS.
<img width="1280" height="960" alt="image" src="https://github.com/user-attachments/assets/8e95f23f-4d59-4be2-ba5b-5241dc37c1df" />
<img width="1187" height="2560" alt="image" src="https://github.com/user-attachments/assets/c1bc3934-0c2f-42d6-8c6c-a191fdd57a1e" />
<img width="1280" height="960" alt="image" src="https://github.com/user-attachments/assets/a5d071d6-651b-41e1-953f-907594efc92d" />

