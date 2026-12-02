# NanoLink

An open DIY control and telemetry system for fixed-wing RC aircraft.

NanoLink combines a handheld Arduino Nano transmitter, an STM32F401 aircraft
controller, an STM32F401 ground station, and a desktop debug monitor into a
single hobby flight-control toolchain. The transmitter talks to the aircraft
over an nRF24 RC link, the aircraft streams sensor and GPS telemetry back to the
ground station, and the ground station forwards it to a computer over USB.

## Table of contents

- [System](#system)
- [Features](#features)
- [Hardware](#hardware)
- [Firmware projects](#firmware-projects)
- [Build & flash](#build--flash)
- [Desktop debug monitor](#desktop-debug-monitor)
- [Repository structure](#repository-structure)
- [Documentation](#documentation)
- [Safety](#safety)
- [License](#license)

## System

```mermaid
flowchart LR
  TX[Arduino Nano transmitter] <-->|nRF24 RC link| FC[STM32F401 aircraft controller]
  IMU[MPU9250 + BMP280] -->|I2C| FC
  GPS[GPS] -->|UART| FC
  FC -->|USB diagnostics - bench mode| PC[Computer]
  FC -->|nRF24 telemetry| GS[STM32F401 ground station]
  GS -->|USB serial| PC
```

- **Transmitter** — reads the pilot's sticks and switches and sends throttle,
  roll, pitch, arming, and auxiliary control data.
- **Aircraft controller** — receives pilot commands, drives the motor ESC and
  two elevon servos, and reads the onboard motion and pressure sensors.
- **Ground station** — receives aircraft sensor data and makes it available to a
  computer over USB serial. The aircraft does not need a computer connection
  during operation.

The radio link is **role-based and fire-and-forget**: the transmitter only
sends, the ground station only listens, and the aircraft stays in receive mode
almost continuously, sending a full telemetry snapshot (sensor + control + GPS)
every 3 seconds or when a transmitter trigger button is pressed.

## Features

- Manual RC control with dual-rate throw via the transmitter's A4
  control-authority knob.
- Elevon mixing for two-servo fixed-wing airframes.
- Self-level stabilization (complementary filter + P(D) angle controller),
  selected with the transmitter's 3-position switch.
- Link-loss failsafe: on lost RC, the ESC goes to idle and both elevons center.
- MPU9250 + BMP280 + GPS data acquisition (accel, gyro, mag, pressure,
  temperature, position).
- nRF24 telemetry snapshots every 3 s or on demand.
- Ground-to-aircraft command link with mission planning (store + acknowledge).
- RC sniffer mode to bench-test the transmitter with no aircraft connected.
- Read-only desktop debug monitor with a map and mission planner.

## Hardware

| Unit | Board | Role |
| --- | --- | --- |
| Transmitter | Arduino Nano (ATmega328P) | reads sticks/switches, sends RC packets |
| Aircraft controller | STM32F401 Black Pill | drives ESC + 2 elevons, reads sensors, sends telemetry |
| Ground station | STM32F401 Black Pill | receives telemetry, forwards over USB, SSD1306 OLED |
| Sensors | MPU9250 + BMP280 (+ GPS) | IMU, barometer, position |
| Radio | nRF24 (EBYTE E01-2G4M27D) | RC link, telemetry, command link |

Pin assignments, power requirements, and the ST-Link SWD wiring are documented in
the [hardware guide](docs/hardware-wiring.md).

## Firmware projects

Each unit is an independent PlatformIO project:

| Project | Location | Board |
| --- | --- | --- |
| Handheld transmitter | `firmware/transmitter_nano/` | Arduino Nano / ATmega328P |
| Aircraft controller | `firmware/aircraft_f401/` | STM32F401 Black Pill |
| Computer ground station | `firmware/ground_station_f401/` | STM32F401 Black Pill |

## Build & flash

A single helper builds and flashes each unit, waiting for the programmer and
retrying the upload so it works on the first attempt:

```sh
./tools/flash.sh build        # compile all three firmwares
./tools/flash.sh aircraft     # flash the aircraft controller (ST-Link)
./tools/flash.sh gcs          # flash the ground station (ST-Link)
./tools/flash.sh tx           # flash the Nano transmitter (USB serial)
./tools/flash.sh monitor gcs  # open the serial monitor
./tools/flash.sh devices      # list connected programmers / serial ports
```

The STM32 projects patch the stm32duino SPI driver at build time (see
`firmware/common/spi_fix.py`) to work around an SPI1 enable bug on the F401/F411
Black Pill that otherwise hangs the radio link. The fix is applied automatically
and survives framework reinstallation.

## Desktop debug monitor

`ground_app/` is a read-only visual monitor (Python + PySide6) with two
connection modes:

- **Direct USB diagnostics** — connect the aircraft F401 directly to inspect IMU,
  barometer, and GPS data. This diagnostic build disables nRF reception and PWM
  outputs.
- **Ground-station telemetry** — connect the computer to the ground F401 to
  inspect radio status, aircraft-reported RC inputs, sensor data, GPS, and packet
  counters.

The monitor includes an **Overview** tab (subsystem status, attitude horizon,
sensor plots, GPS), a **Transmitter** tab (stick channels, switches, trim
buttons), a **Packets** tab (raw JSON and nRF24 payload bytes), and a **Map /
Mission** tab with OpenStreetMap tiles, a live position track, and waypoint/loiter
planning.

Install and run:

```sh
cd ground_app
python -m venv .venv
source .venv/bin/activate
python -m pip install -r requirements.txt
python main.py
```

See [`ground_app/README.md`](ground_app/README.md) for the full usage, connection
modes, mission planning, and bench-test instructions.

## Repository structure

```
.
├── firmware/
│   ├── transmitter_nano/     # Arduino Nano transmitter
│   ├── aircraft_f401/        # STM32F401 aircraft controller
│   ├── ground_station_f401/  # STM32F401 ground station
│   └── common/               # shared radio init, telemetry protocol, SPI fix
├── ground_app/               # desktop debug monitor (Python / PySide6)
├── docs/
│   ├── hardware-wiring.md    # pinouts and power requirements
│   └── system-design.md      # radio packets, telemetry, stabilization
├── tools/flash.sh            # one-shot build & flash helper
├── LICENSE
└── README.md
```

## Documentation

- [Hardware wiring](docs/hardware-wiring.md) — pinouts, sensor connections, and
  ST-Link programming.
- [System design](docs/system-design.md) — RC/telemetry packet layout,
  stabilization, command link, and failsafe behavior.
- [Transmitter project](firmware/transmitter_nano/README.md) — transmitter build
  options and controls.
- [Desktop monitor](ground_app/README.md) — connection modes, map/mission
  planning, and troubleshooting.

## Safety

NanoLink is an experimental hobby project, not certified flight-control
equipment. Verify control directions, arming, failsafe behavior, power wiring,
and sensor readings on the bench before flight. Remove the propeller during
initial electrical and control-surface checks.

## License

[MIT](LICENSE) © Arda Aycan
