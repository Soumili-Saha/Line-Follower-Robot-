# LFR(Line Follower Robot)

A PlatformIO-based firmware project for a line-following robot, built around motor control, sensor input, and a configurable set of default parameters.

## Project Structure

| File | Description |
|---|---|
| `main.cpp` | Entry point — initializes the system and runs the main control loop |
| `MotorControl.h` / `MotorControl.cpp` | Motor driver logic (speed, direction, PID or basic control) |
| `Sensor.h` / `Sensor.cpp` | Line sensor reading and processing |
| `PinDefinitions.h` | Microcontroller pin mappings for motors and sensors |
| `GlobalVariables.h` | Shared/global state used across modules |
| `Defaults.h` | Default configuration values and tunable constants |
| `platformio.ini` | PlatformIO project configuration (board, framework, libraries) |
| `LICENSE` | MIT License |

## Requirements

- [PlatformIO](https://platformio.org/) (via VS Code extension or CLI)
- Compatible microcontroller board (update in `platformio.ini`)
- USB cable for flashing

## Getting Started

1. Clone the repository:
   ```bash
   git clone https://github.com/Soumili-Saha/Line-Follower-Robot-.git
   cd LFR
   ```
2. Open the folder in VS Code with the PlatformIO extension installed (it will detect `platformio.ini` automatically).
3. Connect your board via USB.
4. Build and upload:
   ```bash
   pio run --target upload
   ```

## Configuration

Tunable parameters (motor speeds, thresholds, PID constants, etc.) can be adjusted in `Defaults.h` before building.

## License

This project is licensed under the MIT License — see the [LICENSE](./LICENSE) file for details.

## Contributing

Contributions, issues, and feature requests are welcome. Feel free to open a pull request or issue.
