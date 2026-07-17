# ROBOFEST 2025 Micromouse - Final Robot Code

This repository contains the Arduino/ESP32 code folder reserved for the final robot program used by our Micromouse project for **SLIIT ROBOFEST 2025 - University Category**.

> Status note: this repository currently contains an earlier version of the final code. The exact code version uploaded to the robot for the competition will be updated here when it is recovered.

## Project Summary

Our robot was built for the ROBOFEST 2025 Micromouse challenge, where a fully autonomous robot must explore and solve a maze as quickly as possible. Our team reached around **7th place** in the competition.

The final robot platform used:

- ESP32 controller
- VL53L0X time-of-flight distance sensors
- TCA9548A I2C multiplexer
- MPU6050 gyro/IMU
- DC motors with encoders
- Custom PCB and compact two-wheel chassis

## Photos

| Robot in maze | Robot on arena |
| --- | --- |
| ![Robot in preliminary maze](assets/robot-in-preliminary-maze.jpeg) | ![Robot on line-following arena](assets/robot-line-following-arena.jpeg) |

| Circuit schematic |
| --- |
| ![Micromouse circuit schematic](assets/micromouse-circuit-schematic.jpeg) |

## Competition Details

The official technical specification PDF is included here:

```text
docs/ROBOFEST-2025-University-Category-Technical-Specifications-V2.pdf
```

Key competition notes from the specification:

- Event: SLIIT ROBOFEST 2025 - University Category
- Challenge: Autonomous Micromouse maze solving
- Maze: 16 x 16 cells
- Cell size: 18 cm x 18 cm
- Robot size limit: 14.5 cm x 14.5 cm
- Final competition date: 7 October 2025

## Code Folder

Open this sketch in Arduino IDE:

```text
Micromouse_Final_Code/Micromouse_Final_Code.ino
```

## Required Arduino Libraries

- `Wire`
- `VL53L0X`
- `MPU6050_tockn`
- `EEPROM`

## Notes

- This repo is intended to hold the final upload-ready program.
- The current code is kept as a placeholder/version archive until the latest final competition code is added.
- Hardware tuning values such as encoder distance, wall thresholds, motor speeds, and PID constants may need recalibration before uploading to a robot.
