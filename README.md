# STM32 Two-Wheel Self-Balancing Robot

Embedded firmware for a two-wheel self-balancing vehicle based on the STM32F411CEU6. The design combines IMU-based attitude estimation, encoder feedback, cascaded PID control and wireless commands on a FreeRTOS-based platform.

**Project status:** physical prototype with indoor and track demonstrations recorded. The firmware snapshot in this repository has not been independently rebuilt or validated against the exact hardware revision shown in the videos.

## Hardware demonstration

- [Indoor robot demonstration (MP4, 41 seconds)](media/indoor-demo.mp4)
- [Track demonstration (MP4, 42 seconds)](media/track-demo.mp4)

## Technical highlights

- **Attitude estimation:** ICM-20948 accelerometer and gyroscope data over SPI, processed by the VQF orientation filter through a C/C++ wrapper.
- **Cascaded control:** outer wheel-speed PID computes a target pitch; inner pitch PID computes the balancing motor command.
- **Motor actuation:** dual PWM channels, direction GPIOs, encoder feedback and differential steering.
- **Wireless interface:** E22 LoRa command reception and telemetry, UART/DMA, frame validation and link monitoring.
- **Real-time scheduling:** FreeRTOS tasks with nominal 1 ms main-control, 2 ms command-processing, 50 ms telemetry-update and 500 ms debug periods. Encoder speed sampling is configured for 20 ms.
- **Control protections:** motor-enable/disarm logic, command range checking, tilt-related command handling and motor output saturation.

## Control architecture

```mermaid
flowchart LR
    Radio[LoRa commands] --> Cmd[Command processing]
    Cmd --> Speed[Speed PID]
    Encoder[Wheel encoders] --> Speed
    Speed --> Target[Target pitch]
    IMU[ICM-20948] --> VQF[VQF orientation filter]
    VQF --> Angle[Pitch PID]
    Target --> Angle
    Angle --> Motor[Motor mixing and PWM]
    Cmd --> Motor
    Motor --> Wheels[Left and right motors]
    Wheels --> Encoder
```

## Firmware organization

| Component | Location | Purpose |
| --- | --- | --- |
| Application and control tasks | `Core/Src/main.c` | Scheduling, cascaded control, motor mixing and telemetry |
| IMU interface | `Core/Src/icm20948_src/` | SPI sensor acquisition and attitude estimation integration |
| PID | `Core/Src/pid_src/` | Linear and angle PID calculations |
| Encoder and motor | `Core/Src/encoder_src/` | Speed estimation and PWM/direction control |
| LoRa | `Core/Src/lora_src/` | Wireless data handling |
| VQF and wrapper | `Core/Src/vqf_src/` | Orientation estimation and C/C++ interface |
| Filters and helpers | `Core/Src/lpf_src/`, `Core/Src/xvuz_src/` | Filtering and utility functions |
| Hardware configuration | `XeCanBang.ioc` | STM32CubeMX pin and peripheral configuration |
| Dependencies | `Drivers/`, `Middlewares/` | STM32 HAL, CMSIS and FreeRTOS |

## Build instructions

The original CMake project is retained, including its startup file, linker script and STM32CubeMX configuration (STM32Cube FW_F4 V1.28.3).

Install CMake 3.22+, Ninja and the GNU Arm Embedded toolchain (`arm-none-eabi-gcc`, `g++`, and `objcopy` on PATH), then run from the repository root:

```sh
cmake --preset Debug
cmake --build --preset Debug
```

The configured build produces `XeCanBang.elf`, `.hex` and `.bin` in `build/Debug/`. This build procedure is based on the supplied configuration and has not been executed for this repository package. Check the hardware pinout and calibration before operating the vehicle. This prototype is not a safety-certified controller.

## Credits and dependencies

The application source is presented as a project snapshot; individual contribution breakdown and competition results are not asserted here. Vendor code and upstream authorship notices are retained. See [third-party notices](THIRD_PARTY_NOTICES.md) for dependencies and publication considerations.
