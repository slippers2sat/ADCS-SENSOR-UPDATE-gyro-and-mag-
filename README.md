# ADCS Sensor Firmware

Firmware for an STM32-based Attitude Determination and Control System (ADCS) sensor board. It reads gyroscope and magnetometer data, collects debug telemetry, controls board peripherals, and supports receiving and storing incoming image data in external flash memory.

## Overview

This project provides embedded C firmware for the Antarikchya Pratisthan Nepal ADCS sensor hardware. It uses the STM32F427VIT6 microcontroller to acquire attitude-related sensor measurements and communicate with spacecraft subsystems and onboard storage.

The firmware addresses the need for a single sensor-control application that can:

- Initialize and sample an IAM-20380 gyroscope.
- Initialize and read an MMC5983MA three-axis magnetometer.
- Encode gyroscope and magnetometer measurements for transmission or storage.
- Interface with MT25-series serial flash memory.
- Capture UART/DMA data and stop flash writing when a JPEG end marker (`FF D9`) is detected.
- Control PWM outputs, 5 V magnetorquer power, and 6 V power rails.

## Features

- IAM-20380 gyroscope initialization and angular-rate measurement
- MMC5983MA three-axis magnetometer initialization and 18-bit data acquisition
- Gyroscope conversion to degrees per second and radians per second
- Magnetometer conversion to microteslas with three-axis magnitude calculation
- SPI communication for sensors and external flash memory
- MT25-style serial flash read, write, erase, status, and protection operations
- UART communication and DMA reception for external data
- JPEG end-marker detection (`0xFF 0xD9`) during incoming UART data capture
- STM32 HAL-based GPIO, SPI, UART, DMA, PWM, and timer configuration
- Debug output for sensor and flash status messages

## Technologies Used

- C
- STM32CubeIDE
- STM32F4 HAL
- CMSIS
- STM32F427VIT6 (`STM32F4`, LQFP100)
- SPI, UART, DMA, GPIO, and PWM peripherals
- STMicroelectronics STM32F4 firmware library
- GNU Make / Eclipse project configuration

## Hardware and Peripherals

The STM32CubeMX configuration (`ADCS_TEMP.ioc`) defines the following main peripherals:

| Interface | Purpose |
| --- | --- |
| SPI2 | MT25 external flash memory interface |
| SPI4 | IAM-20380 gyroscope and MMC5983MA magnetometer interface |
| USART2 | 57600-baud sun-sensor interface |
| USART3 | 115200-baud UART/DMA data receiver |
| UART7 | 115200-baud UART interface |
| TIM1 | PWM outputs for control signals |
| TIM3 | PWM outputs for control signals |
| DMA1 Stream1 | USART3 circular DMA reception |

Configured system peripherals include a 120 MHz core clock, 8 MHz external oscillator, SysTick, and hardware reset/interrupt support.

## Installation

### Prerequisites

- STM32CubeIDE
- STM32Cube HAL/F4 support
- An ST-Link or compatible debug probe
- STM32F427VIT6-based ADCS hardware
- Connected IAM-20380, MMC5983MA, and serial flash devices

### Clone and Import

```bash
git clone https://github.com/slippers2sat/ADCS-SENSOR-UPDATE-gyro-and-mag-.git
cd ADCS-SENSOR-UPDATE-gyro-and-mag-
```

Open STM32CubeIDE, then import the repository as an existing project:

1. Select **File → Import → General → Existing Projects into Workspace**.
2. Choose the repository directory.
3. Import the project and build it with **Project → Build Project**.

The `ADCS_TEMP.ioc` file can be opened in STM32CubeMX integration to review or regenerate peripheral configuration.

## Usage

Build the firmware and flash it to the STM32F427VIT6 board using an ST-Link probe or another supported programmer.

After reset, the firmware:

1. Initializes the STM32 clock, GPIO, SPI, UART, DMA, and timers.
2. Enables the 5 V magnetorquer rail and starts the configured PWM outputs.
3. Starts DMA-based reception on USART3.
4. Initializes the IAM-20380 gyroscope.
5. Samples gyroscope and magnetometer data in the main loop.
6. Prints debug measurements and flash identification information through the debug UART.
7. Captures incoming UART bytes and stores complete 256-byte flash pages.

Sensor measurements are packaged as high-byte/low-byte 16-bit values:

- Gyroscope X, Y, and Z angular rates
- Magnetometer X, Y, and Z fields
- A fixed status byte

The magnetometer output is currently mapped and converted in `Mag_Sensor.c`, while the gyroscope is read and processed in `IAM_Sensor.c`.

> Flash and UART features may require hardware-specific wiring and configuration. Review the pin assignments in `ADCS_TEMP.ioc` and `Core/Src/main.c` before deployment.

## Project Structure

```text
.
├── Core/
│   ├── Inc/                 # Application headers and HAL configuration
│   ├─ Src/                  # Application, sensor, flash, HAL, and startup code
│   └── Startup/             # STM32 startup assembly
├── Drivers/
│   ├── CMSIS/               # ARM CMSIS and STM32 device definitions
│   └── STM32F4xx_HAL_Driver/# STM32 HAL source and headers
├── Debug/                   # Build/debug artifacts
├── ADCS_TEMP.ioc            # STM32CubeMX peripheral and pin configuration
├── ADCS_TEMP Debug.cfg      # ST-Link debug configuration
├── ADCS_TEMP Debug.launch   # STM32CubeIDE debug launch configuration
├── STM32F427VITX_FLASH.ld   # Flash memory linker script
├── STM32F427VITX_RAM.ld     # RAM linker script
└── Makefile                 # Build configuration
```

### Important Source Files

- `Core/Src/main.c` — system initialization and main firmware loop
- `Core/Src/IAM_Sensor.c` — IAM-20380 SPI driver and gyroscope calculations
- `Core/Src/Mag_Sensor.c` — MMC5983MA initialization and magnetometer calculations
- `Core/Src/2U_IMU.c` — combined IMU acquisition interface
- `Core/Src/MT25.c` — serial flash read, write, erase, and status operations
- `Core/Src/RCFilter.c` — low-pass filter implementation
- `Core/Src/ADCS_Debug.c` — debug output support
- `Core/Src/stm32f4xx_it.c` — STM32 interrupt handlers

## Contributing

Contributions are welcome. To contribute:

1. Fork the repository.
2. Create a descriptive feature branch.
3. Keep hardware-dependent constants and pin assignments clearly documented.
4. Test SPI, UART, DMA, and flash changes on the target STM32 hardware.
5. Submit a pull request describing the change and test procedure.

Please avoid committing generated IDE build artifacts unless they are intentionally part of the project configuration.

## License

This project is open source and released under the MIT License.

See the [LICENSE](./LICENSE) file for details.

## Acknowledgements

- Antarikchya Pratisthan Nepal
- STMicroelectronics for the STM32F4 HAL and CMSIS libraries
- Contributors to the IAM-20380, MMC5983MA, and serial flash drivers used by this firmware