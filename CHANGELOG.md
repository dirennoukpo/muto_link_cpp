# Changelog

All notable changes to **MUTO Link C++** are documented in this file.

The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.1.0/),
and this project adheres to [Semantic Versioning](https://semver.org/spec/v2.0.0.html).

## [Unreleased]

### Added

- Documentation overhaul: full English documentation, Doxygen setup, and
  expanded guides.
  - `docs/architecture.md` — the four-layer design, ownership model,
    dependency-injection/testability story, and end-to-end call walk-throughs.
  - `docs/protocol.md` — the definitive wire-protocol reference (frame anatomy,
    checksum with worked examples, register map, servo and IMU encodings).
  - `docs/getting-started.md` — prerequisites, build, tests, first servo and IMU
    programs, running the examples, and troubleshooting.
  - `docs/bindings.md` — using the C API from Python (ctypes), Rust, Go, and via
    the `dlopen` loader pattern.
  - `CONTRIBUTING.md` — build/test workflow, coding conventions, and how to add
    a new register or command.
  - `CHANGELOG.md` — this file.

## [1.0.0] — Initial release

### Added

- **Servo control** via the `Driver` class: torque enable/disable
  (`torqueOn`/`torqueOff`), positioning with speed control (`servoMove`, servos
  1–18, angles clamped to ±90°), angle read-back (`readServoAngle`,
  `readServoAngleDeg`), and low-level register access (`read`/`write`) with
  configurable timeout, retries, and checksum validation via `DriverOptions`.
- **IMU support** via the `Sensor` class (extends `Driver`): fused Euler angles
  (`getImuAngle`, `getImuAngleDegrees`), raw 9-axis accel/gyro/mag data
  (`getRawImuData`, `getImuPhysical`), and static unit conversions (`toDegrees`,
  `toG`, `toMs2`, `toDegPerSec`).
- **Wire protocol** utilities in the `Protocol` class: frame building,
  checksum computation, frame validation, and big-endian 16-bit pack/unpack.
- **USB/UART serial transport** (`UsbSerial`) over an abstract `Transport`
  interface, using POSIX `fcntl`/`termios`/`select` (raw mode, 8N1, no flow
  control, timed non-blocking reads). Supported bauds: 9600, 19200, 38400,
  57600, 115200, 230400, 460800.
- **Typed error hierarchy** rooted at `Error` (`TransportError`,
  `ProtocolError`, `TimeoutError`, `ValidationError`).
- **C API** (`c_api.h`) exposing a flat `extern "C"` surface for FFI consumers
  (Python, Rust, Go), wrapping a `Sensor` behind an opaque handle with a
  `0`/`-1` return convention and `muto_last_error`.
- **CMake package**: a `SHARED` library target `muto_link_cpp_lib` (alias
  `muto_link::muto_link_cpp_lib`, version 1.0.0, SOVERSION 1, hidden
  visibility), install rules, and a `find_package(muto_link_cpp)` config.
- **Unit tests** (`protocol_tests`, `driver_tests`, `sensor_tests`) built on a
  `FakeTransport`, registered with CTest and runnable without hardware.
- **Examples**: `servo_quickstart`, `servo_test`, `imu_raw_loop`,
  `imu_raw_loop_loader` (C `dlopen` loader), and a Python `ctypes` client.

[Unreleased]: https://keepachangelog.com/
[1.0.0]: https://keepachangelog.com/
