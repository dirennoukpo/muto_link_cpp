# Architecture

MUTO Link C++ is a C++17 library for communicating with and controlling the
**MUTO-rs** robot (by TEKBOT Robotics, Bénin) over a serial link (USB / UART).
Everything lives in a single namespace, `muto_link`, and the project builds a
shared library (`muto_link_cpp_lib`).

This document describes the internal design. For the exact bytes on the wire,
see [protocol.md](protocol.md). To get up and running, see
[getting-started.md](getting-started.md).

## Design goals

- **Layered separation.** Serial I/O, wire framing, and high-level robot control
  are each isolated in their own layer with a narrow interface.
- **Testability.** The control layers depend on an abstract transport, so the
  full command/response logic can be exercised without any hardware using a fake
  transport (see [Dependency injection and testability](#dependency-injection-and-testability)).
- **RAII ownership.** Resources (the serial file descriptor, the transport
  object) are owned by objects that release them deterministically.
- **Typed error handling.** Failures surface as a small, typed exception
  hierarchy rooted at `muto_link::Error`.

## The four layers

The library is organized bottom-to-top into four layers. Each higher layer
depends only on the layer directly below it (through an interface where
relevant).

```
+-------------------------------------------------------------+
|  Layer 4:  Sensor      (final, extends Driver)              |
|            IMU reads + unit conversions (deg, m/s^2, deg/s) |
+-------------------------------------------------------------+
|  Layer 3:  Driver      (owns unique_ptr<Transport>)         |
|            High-level servo control, low-level read/write   |
+-------------------------------------------------------------+
|  Layer 2:  Protocol    (static utilities)                   |
|            Framing, checksum, big-endian pack/unpack        |
+-------------------------------------------------------------+
|  Layer 1:  Transport   (abstract)                           |
|            +-- UsbSerial (POSIX: fcntl / termios / select)  |
|            +-- FakeTransport (tests only)                   |
+-------------------------------------------------------------+
                          |
                          v
                 Serial line to MUTO-rs
```

An additional **C API** layer ([c_api.h](../include/muto_link/c_api.h),
[c_api.cpp](../src/c_api.cpp)) wraps a `Sensor` behind an `extern "C"` surface
for foreign-function interfaces (Python, Rust, Go, …). See
[bindings.md](bindings.md).

### Layer 1 — Transport

`Transport` ([transport.hpp](../include/muto_link/transport.hpp)) is an abstract
interface for a byte-oriented serial link. It declares four operations:

| Method | Purpose |
| --- | --- |
| `open()` | Open the connection. |
| `close()` | Close the connection; safe to call multiple times. |
| `write(data)` | Send all bytes; returns the count written. |
| `read(size, timeout_sec)` | Read up to `size` bytes, returning whatever arrived before the timeout. |

`UsbSerial` ([transport.cpp](../src/transport.cpp)) is the concrete,
**POSIX-only** implementation. It uses `open`/`fcntl`, `termios` (`cfmakeraw`,
`cfsetispeed`/`cfsetospeed`, `tcsetattr`), `select` for timed reads, and
`tcdrain` after writes. It configures the port as raw mode, 8N1, no hardware
flow control, non-blocking. It holds the file descriptor `fd_` and closes it in
its destructor. Because it relies on POSIX APIs, it works on Linux (and other
Unix-like systems) and is **not supported on Windows**.

`read()` never blocks indefinitely: it computes a deadline from the timeout and
uses `select()` in a loop, returning as soon as it has `size` bytes or the
deadline passes — so a partial read is a normal, expected outcome that the
`Driver` layer handles.

### Layer 2 — Protocol

`Protocol` ([protocol.hpp](../include/muto_link/protocol.hpp),
[protocol.cpp](../src/protocol.cpp)) is a stateless collection of **static**
utilities. It knows the MUTO wire format and nothing about serial ports:

- `buildFrame(instruction, address, data)` — assemble a complete, valid frame.
- `checksum(payload)` — compute the frame checksum.
- `validateFrame(frame)` — verify a received frame (header, tail, length,
  checksum).
- `packUint16BE(value)` / `unpackUint16BE(bytes)` — 16-bit big-endian
  conversions.

The `Instruction` enum (`Write = 0x01`, `Read = 0x02`, `Reply = 0x12`) and the
frame constants (`kHeader1`, `kHeader2`, `kTail1`, `kTail2`, `kMaxData`) also
live here. The complete format is documented in [protocol.md](protocol.md).

### Layer 3 — Driver

`Driver` ([driver.hpp](../include/muto_link/driver.hpp),
[driver.cpp](../src/driver.cpp)) provides high-level servo control and
low-level register access. It **owns** a `std::unique_ptr<Transport>` and is
configured by a `DriverOptions` struct:

```cpp
struct DriverOptions {
    double read_timeout_sec = 0.05;  // must be > 0
    int    retry_count      = 1;     // forced to >= 1
    bool   validate_checksum = true;
};
```

Public surface:

| Method | Description |
| --- | --- |
| `open()` / `close()` | Delegate to the transport. |
| `torqueOn()` / `torqueOff()` | Enable / disable torque on all servos. |
| `servoMove(id, angle_deg, speed)` | Move servo `id` (1–18) to an angle (−90…+90, clamped). |
| `readServoAngle(id)` | Return the raw 18-byte servo-angle response. |
| `readServoAngleDeg(id)` | Return one servo's angle parsed to degrees. |
| `readServoState(id)` | Convenience wrapper returning a `ServoState`. |
| `write(address, data)` | Low-level register write (with retries). |
| `read(address, data)` | Low-level register read: send, receive, validate, return payload (with retries). |

`Driver::read()` is the heart of the request/response machinery; its exact flow
is walked through in [Sequence: a read](#sequence-a-read-getimuangle). The
constructor throws `std::invalid_argument` if the transport is null or if
`read_timeout_sec <= 0`.

### Layer 4 — Sensor

`Sensor` ([sensor.hpp](../include/muto_link/sensor.hpp),
[sensor.cpp](../src/sensor.cpp)) is declared `final` and **extends `Driver`**
(`class Sensor final : public Driver`). It inherits every `Driver` capability
(so a `Sensor` can also drive servos) and adds IMU functionality:

| Method | Returns |
| --- | --- |
| `getImuAngle()` | `IMUAngleData` — raw roll/pitch/yaw (LSB) + temperature (°C). |
| `getImuAngleDegrees()` | `EulerAnglesDeg` — roll/pitch/yaw in degrees + temperature. |
| `getRawImuData()` | `RawIMUData` — raw 9-axis accel/gyro/mag (LSB). |
| `getImuPhysical()` | `Imu9AxesPhysical` — accel (m/s²), gyro (°/s), mag (raw). |

It also exposes the static conversions `toDegrees`, `toG`, `toMs2`,
`toDegPerSec` and the scale constants `kGravityMs2`, `kAccelScale`, `kGyroScale`,
`kAngleScale`. `Sensor` reuses `Driver`'s constructors via
`using Driver::Driver;`, so it takes the same `unique_ptr<Transport>` (+ optional
`DriverOptions`).

## Responsibility-to-file map

| Responsibility | Header | Source |
| --- | --- | --- |
| Abstract transport interface | [transport.hpp](../include/muto_link/transport.hpp) | — |
| Concrete USB/UART serial transport | [transport.hpp](../include/muto_link/transport.hpp) | [transport.cpp](../src/transport.cpp) |
| Wire framing, checksum, endian helpers | [protocol.hpp](../include/muto_link/protocol.hpp) | [protocol.cpp](../src/protocol.cpp) |
| Servo control, low-level read/write, retries | [driver.hpp](../include/muto_link/driver.hpp) | [driver.cpp](../src/driver.cpp) |
| IMU reads and unit conversions | [sensor.hpp](../include/muto_link/sensor.hpp) | [sensor.cpp](../src/sensor.cpp) |
| Typed exception hierarchy | [errors.hpp](../include/muto_link/errors.hpp) | — |
| Shared-library export macro | [export.hpp](../include/muto_link/export.hpp) | — |
| C / FFI API | [c_api.h](../include/muto_link/c_api.h) | [c_api.cpp](../src/c_api.cpp) |
| Fake transport for unit tests | [test_support.hpp](../tests/test_support.hpp) | — |

## Ownership model

The ownership graph is a straight line, expressed with `std::unique_ptr`:

```
Driver / Sensor
   └── owns std::unique_ptr<Transport>   (transport_)
              └── UsbSerial owns int fd_  (the OS file descriptor)
```

- A caller constructs a `Transport` (typically `UsbSerial`) and **moves** it into
  the `Driver`/`Sensor` constructor. From that point the driver owns it.
- When the driver is destroyed, the `unique_ptr` destroys the transport, whose
  destructor closes the file descriptor. There is no manual cleanup and no
  double-free risk.
- The transport is stored as a `protected` member (`transport_`) so that
  `Sensor` can reach it, but it is never exposed publicly.

## Dependency injection and testability

Because `Driver`/`Sensor` depend on the **abstract** `Transport` rather than on
`UsbSerial`, any conforming transport can be injected. The unit tests exploit
this with `FakeTransport` ([test_support.hpp](../tests/test_support.hpp)), an
in-memory transport that:

- records every `write()` (`write_calls`, `last_write`);
- serves a scripted response from a `next_read` buffer, advanced by a cursor so
  that the driver's multi-step read (3-byte header, then the remainder) works
  exactly as it would against real hardware;
- throws when used while "closed", mirroring `UsbSerial`.

This lets `protocol_tests`, `driver_tests`, and `sensor_tests` verify framing,
retries, validation, and parsing deterministically with no serial device
attached. A test typically loads `next_read` with a hand-built reply frame,
invokes a `Driver`/`Sensor` method, and asserts on both `last_write` (the frame
the driver emitted) and the parsed result.

## Sequence: a write (servoMove)

`servoMove` is a fire-and-forget write — it sends a frame and does not wait for a
reply.

```
Caller            Driver                       Protocol            Transport
  |  servoMove(5,90,400)                          |                    |
  |----------------->| validate id in 1..18       |                    |
  |                  | clamp angle to [-90,90]     |                    |
  |                  | map 90deg -> byte 0x7F      |                    |
  |                  | pack speed 400 -> BE bytes  |                    |
  |                  | data=[5,0x7F,0x01,0x90]     |                    |
  |                  | buildFrame(Write,0x40,data)-------------------->|
  |                  |<----------------------------  frame bytes        |
  |                  | transport_->write(frame) ----------------------->| bytes go out
  |<-----------------|  (returns void)             |                    |
```

Note: `servoMove`, `torqueOn`, and `torqueOff` call `transport_->write()`
directly (no retry loop). The retry logic lives in the low-level
`Driver::write(address, data)` and `Driver::read(address, data)` helpers.

## Sequence: a read (getImuAngle)

`getImuAngle` issues a `Read` request and parses the `Reply` frame. It routes
through `Driver::read()`, which owns the timeout/validation/retry logic.

```
Caller        Sensor            Driver::read(0x60,{0x07})        Transport
  | getImuAngle()  |                       |                         |
  |--------------->| read(0x60,{0x07}) ---->|                         |
  |                |                        | buildFrame(Read,0x60,{0x07})
  |                |                        | transport_->write(req) ->| request out
  |                |                        | read(3, timeout) -------->| <- header
  |                |                        | check 0x55 0x00          |
  |                |                        | LEN = header[2]          |
  |                |                        | read(LEN-3, timeout) ---->| <- rest
  |                |                        | check size, tail,        |
  |                |                        |   checksum (if enabled)  |
  |                |<-- payload (7 bytes) --| return frame[5 .. end-3] |
  |                | unpackUint16BE x3      |                         |
  |                | + temperature byte     |                         |
  |<-- IMUAngleData|                        |                         |
```

Step by step, `Driver::read()`:

1. Builds a `Read` frame for the address and writes it.
2. Reads a 3-byte header with `read_timeout_sec`; a short read raises
   `TimeoutError`.
3. Validates the header is `0x55 0x00` (`ValidationError` otherwise).
4. Takes `LEN` from the third header byte and reads `LEN − 3` more bytes.
5. Reassembles the full frame and validates size, tail, and — when
   `validate_checksum` is set — the checksum.
6. Returns the payload `frame[5 .. end − 3]`, i.e. the frame with its 2 header
   bytes, `LEN`, `INSTR`, and `ADDR` stripped from the front and its `CHK` plus
   2 tail bytes stripped from the back.

On any failure it retries up to `retry_count` times; if the retries are
exhausted the exception propagates. `Sensor::getImuAngle` then checks the payload
is exactly 7 bytes and decodes three big-endian `uint16` angles plus the
temperature byte. `getRawImuData` is identical but requests register `0x61` and
decodes 18 bytes into nine axes.

## Error model

All library-specific exceptions derive from `muto_link::Error`, which derives
from `std::runtime_error` ([errors.hpp](../include/muto_link/errors.hpp)):

```
std::runtime_error
   └── Error
        ├── TransportError
        │      └── TimeoutError
        └── ProtocolError
               └── ValidationError
```

Argument-level programming errors (bad `servo_id`, unsupported instruction,
oversized data) are reported with the standard `std::invalid_argument`. See
[protocol.md](protocol.md) and the per-method documentation for which errors each
call can raise.
