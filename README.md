# MUTO Link C++

![C++17](https://img.shields.io/badge/C%2B%2B-17-blue.svg)
![CMake](https://img.shields.io/badge/CMake-%E2%89%A5%203.16-064F8C.svg)
![Platform](https://img.shields.io/badge/platform-Linux%20%7C%20macOS-lightgrey.svg)
![Type](https://img.shields.io/badge/library-shared%20(.so)-green.svg)

A modern **C++17 library for talking to the MUTO-rs robot** (by
[TEKBOT Robotics](#author), Bénin) over a USB/UART serial link. It gives you a
clean, high-level API to drive the robot's servos and read its inertial sensor,
plus a stable C ABI so you can call it from Python, Rust, Go, and other
languages.

- 🎮 **Servo control** — enable/disable torque, position 18 servos precisely with speed control, read back angles.
- 📊 **IMU telemetry** — fused Euler angles (roll/pitch/yaw) + temperature, and full raw 9-axis data (accelerometer, gyroscope, magnetometer) with ready-made unit conversions.
- 🔌 **Serial link** — robust framed protocol with checksums, timeouts, and retries over a POSIX serial port.
- 🧩 **Embeddable** — installable shared library with `find_package()` support and a C API for FFI.

---

## Table of contents

- [Why this library](#why-this-library)
- [Repository layout](#repository-layout)
- [Architecture at a glance](#architecture-at-a-glance)
- [Requirements](#requirements)
- [Build, test, install](#build-test-install)
- [Quick start](#quick-start)
- [Using it in your own project](#using-it-in-your-own-project)
- [Calling from other languages](#calling-from-other-languages-c-api)
- [Examples](#examples)
- [Generating the API documentation](#generating-the-api-documentation-doxygen)
- [Reference tables](#reference-tables)
- [Error handling](#error-handling)
- [Platform support](#platform-support)
- [Documentation map](#documentation-map)
- [License](#license)
- [Author](#author)
- [Contributing](#contributing)

---

## Why this library

Talking to the MUTO-rs board means speaking its serial framing protocol: build
a frame with the right header, length, instruction, register address, payload,
and checksum; send it; then read and validate the reply. This library does all
of that for you and exposes intent-level calls such as:

```cpp
driver.servoMove(5, 90, 1000);      // move servo 5 to +90°
auto angles = sensor.getImuAngleDegrees();   // roll / pitch / yaw in degrees
```

It is designed to be **testable** (the transport is injected, so the logic is
unit-tested without hardware) and **portable across languages** (a thin C ABI
wraps the C++ core).

---

## Repository layout

```
muto_link_cpp/
├── include/muto_link/      Public headers (the API surface)
│   ├── transport.hpp         Serial transport interface + UsbSerial
│   ├── protocol.hpp          Frame format, checksum, (de)serialization
│   ├── driver.hpp            High-level servo Driver + DriverOptions
│   ├── sensor.hpp            IMU Sensor (extends Driver) + data structs
│   ├── errors.hpp            Typed exception hierarchy
│   ├── export.hpp            MUTO_LINK_API visibility macro
│   └── c_api.h               Stable C ABI for FFI
├── src/                    Implementations (.cpp)
├── examples/               Runnable demos (C++, dlopen loader, Python)
├── tests/                  Unit tests (plain assertions, run via CTest)
├── cmake/                  Package-config template for find_package()
├── docs/                   Guides + Doxygen configuration
│   ├── architecture.md       The 4-layer design, in depth
│   ├── protocol.md           The definitive wire-protocol reference
│   ├── getting-started.md    Step-by-step first build & first program
│   ├── bindings.md           Using the C API from other languages
│   ├── documentation.md      Build, view & deploy this documentation
│   └── Doxyfile              Doxygen configuration
├── CMakeLists.txt          Build, tests, examples, install, docs target
├── CONTRIBUTING.md         How to build, test, and contribute
├── CHANGELOG.md            Release notes
└── README.md               This file
```

---

## Architecture at a glance

The library is layered; each layer depends only on the one below it. See
[docs/architecture.md](docs/architecture.md) for the full walk-through.

```
┌──────────────────────────────────────────────┐
│  Sensor    IMU reads + unit conversions       │  (extends Driver)
├──────────────────────────────────────────────┤
│  Driver    Servo commands, retries, parsing   │
├──────────────────────────────────────────────┤
│  Protocol  Frame building / validation        │  (stateless helpers)
├──────────────────────────────────────────────┤
│  Transport Raw serial I/O (UsbSerial)         │  (POSIX termios/select)
└──────────────────────────────────────────────┘
```

| Responsibility | Class | Files |
| --- | --- | --- |
| Move bytes over the serial line | `UsbSerial` (impl. of `Transport`) | [transport.hpp](include/muto_link/transport.hpp) · [transport.cpp](src/transport.cpp) |
| Build & validate protocol frames | `Protocol` | [protocol.hpp](include/muto_link/protocol.hpp) · [protocol.cpp](src/protocol.cpp) |
| Servo control | `Driver` | [driver.hpp](include/muto_link/driver.hpp) · [driver.cpp](src/driver.cpp) |
| IMU access | `Sensor` | [sensor.hpp](include/muto_link/sensor.hpp) · [sensor.cpp](src/sensor.cpp) |
| Error types | `Error` and subclasses | [errors.hpp](include/muto_link/errors.hpp) |
| C ABI for FFI | `muto_*` functions | [c_api.h](include/muto_link/c_api.h) · [c_api.cpp](src/c_api.cpp) |

**Key design choice — dependency injection:** `Driver`/`Sensor` take a
`std::unique_ptr<Transport>`. In production you inject a `UsbSerial`; in tests
you inject a `FakeTransport` ([tests/test_support.hpp](tests/test_support.hpp))
that scripts canned replies. That is what makes the whole stack unit-testable
without a robot attached.

---

## Requirements

- **CMake** ≥ 3.16
- A **C++17** compiler (GCC, Clang, or MSVC ≥ 2017)
- **Linux** or **macOS** (the serial transport is POSIX-only — see
  [Platform support](#platform-support))
- Optional: **Doxygen** + **Graphviz** to build the HTML API reference

---

## Build, test, install

```bash
# 1. Configure and build
cmake -S . -B build
cmake --build build

# 2. Run the unit tests
ctest --test-dir build --output-on-failure

# 3. (Optional) Install the shared library, headers and CMake package
cmake --install build --prefix /your/install/prefix
```

### CMake options

| Option | Default | Effect |
| --- | --- | --- |
| `MUTO_LINK_CPP_BUILD_TESTS` | `ON` | Build and register the unit tests |
| `MUTO_LINK_CPP_BUILD_EXAMPLES` | `ON` | Build the example programs |
| `MUTO_LINK_CPP_BUILD_DOCS` | `OFF` | Add a `docs` target that runs Doxygen |

```bash
cmake -S . -B build -DMUTO_LINK_CPP_BUILD_TESTS=ON -DMUTO_LINK_CPP_BUILD_EXAMPLES=ON
```

The build produces a shared library target `muto_link_cpp_lib`, aliased as
`muto_link::muto_link_cpp_lib`.

> New to the project? Follow [docs/getting-started.md](docs/getting-started.md)
> for serial-port permissions (the `dialout` group), port identification, and a
> complete first program.

---

## Quick start

### Drive a servo

```cpp
#include <iostream>
#include <memory>
#include "muto_link/driver.hpp"
#include "muto_link/transport.hpp"

int main() {
    try {
        auto transport = std::make_unique<muto_link::UsbSerial>("/dev/ttyUSB0", 115200);
        muto_link::Driver driver(std::move(transport));

        driver.open();
        driver.torqueOn();                    // enable torque on all servos
        driver.servoMove(5, 90, 1000);        // servo 5 -> +90° at speed 1000

        int16_t angle = driver.readServoAngleDeg(5);
        std::cout << "Servo 5 angle: " << angle << " deg\n";

        driver.close();
        return 0;
    } catch (const std::exception& e) {
        std::cerr << "Error: " << e.what() << '\n';
        return 1;
    }
}
```

### Read the IMU

```cpp
#include <iostream>
#include <memory>
#include "muto_link/sensor.hpp"
#include "muto_link/transport.hpp"

int main() {
    try {
        auto transport = std::make_unique<muto_link::UsbSerial>("/dev/ttyUSB0");
        muto_link::Sensor sensor(std::move(transport));
        sensor.open();

        // Fused orientation, already in degrees:
        auto a = sensor.getImuAngleDegrees();
        std::cout << "Roll " << a.roll << "°, Pitch " << a.pitch
                  << "°, Yaw " << a.yaw << "°, Temp " << int(a.temperature_c) << "°C\n";

        // Raw 9-axis data + manual conversion:
        auto raw = sensor.getRawImuData();
        std::cout << "Accel X: " << muto_link::Sensor::toMs2(raw.accel_x) << " m/s²\n";
        std::cout << "Gyro  Z: " << muto_link::Sensor::toDegPerSec(raw.gyro_z) << " °/s\n";

        sensor.close();
        return 0;
    } catch (const std::exception& e) {
        std::cerr << "Error: " << e.what() << '\n';
        return 1;
    }
}
```

Compile against the build tree:

```bash
g++ -std=c++17 my_app.cpp -Iinclude -Lbuild -lmuto_link_cpp_lib \
    -Wl,-rpath,build -o my_app
./my_app
```

---

## Using it in your own project

After `cmake --install`, consume the library from any CMake project:

```cmake
cmake_minimum_required(VERSION 3.16)
project(client_app LANGUAGES CXX)

find_package(muto_link_cpp REQUIRED)

add_executable(client main.cpp)
target_link_libraries(client PRIVATE muto_link::muto_link_cpp_lib)
```

If you installed to a custom prefix, point CMake at it with
`-DCMAKE_PREFIX_PATH=/your/install/prefix`.

---

## Calling from other languages (C API)

A flat `extern "C"` surface ([c_api.h](include/muto_link/c_api.h)) wraps the C++
core behind an opaque handle, so any language with C FFI can use it. Every
`int`-returning function returns `0` on success and `-1` on failure; after a
failure, call `muto_last_error()` for a message.

```c
#include <stdio.h>
#include "muto_link/c_api.h"

int main(void) {
    muto_handle* h = muto_create_usb("/dev/ttyUSB0", 115200);
    if (!h) return 1;

    if (muto_open(h) != 0) { muto_destroy(h); return 1; }

    muto_imu_angles angles;
    if (muto_get_imu_angles(h, &angles) == 0)
        printf("roll=%.2f pitch=%.2f yaw=%.2f\n", angles.roll, angles.pitch, angles.yaw);
    else
        fprintf(stderr, "%s\n", muto_last_error(h));

    muto_close(h);
    muto_destroy(h);
    return 0;
}
```

There is a ready-to-run **Python** client
([examples/imu_raw_loop_py.py](examples/imu_raw_loop_py.py)) and a **runtime
`dlopen`** loader ([examples/imu_raw_loop_loader.cpp](examples/imu_raw_loop_loader.cpp)).
See [docs/bindings.md](docs/bindings.md) for Python, Rust, and Go guidance.

---

## Examples

Built when `MUTO_LINK_CPP_BUILD_EXAMPLES=ON`. Each accepts the serial port as
its first argument (default `/dev/ttyUSB0`).

| Example | Executable | What it does |
| --- | --- | --- |
| [servo_quickstart.cpp](examples/servo_quickstart.cpp) | `muto_link_cpp_servo_quickstart` | Minimal: move one servo and read it back |
| [servo_test.cpp](examples/servo_test.cpp) | `muto_link_cpp_servo_test` | Sweep servos 1–5 to +90° |
| [imu_raw_loop.cpp](examples/imu_raw_loop.cpp) | `muto_link_cpp_imu_raw_loop` | Continuous IMU telemetry (C++ API) |
| [imu_raw_loop_loader.cpp](examples/imu_raw_loop_loader.cpp) | `muto_link_cpp_imu_raw_loop_loader` | Same, but loads the `.so` at runtime via `dlopen` + the C API |
| [imu_raw_loop_py.py](examples/imu_raw_loop_py.py) | — | Same telemetry from Python via `ctypes` |

```bash
# C++ IMU telemetry
./build/muto_link_cpp_imu_raw_loop /dev/ttyUSB0

# dlopen loader (library path first, then port)
./build/muto_link_cpp_imu_raw_loop_loader ./build/libmuto_link_cpp_lib.so /dev/ttyUSB0

# Python client (library path first, then port)
python3 examples/imu_raw_loop_py.py ./build/libmuto_link_cpp_lib.so /dev/ttyUSB0
```

---

## Generating the API documentation (Doxygen)

Every public class, method, struct, and the C API is documented with Doxygen
comments. The full step-by-step guide — installing tools, generating, viewing,
and **deploying to GitHub Pages** — is in
[docs/documentation.md](docs/documentation.md). The short version:

**1. Install the tools** (Doxygen required; Graphviz optional, for diagrams):

```bash
# Debian / Ubuntu / WSL
sudo apt-get update && sudo apt-get install -y doxygen graphviz
# Fedora:  sudo dnf install -y doxygen graphviz
# Arch:    sudo pacman -S doxygen graphviz
# macOS:   brew install doxygen graphviz
# Windows: winget install DimitriVanHeesch.Doxygen Graphviz.Graphviz
```

**2. Generate** the browsable HTML reference (output in `docs/api/html/`):

```bash
# Directly (run from the repository root)
doxygen docs/Doxyfile
# → open docs/api/html/index.html

# Or through CMake
cmake -S . -B build -DMUTO_LINK_CPP_BUILD_DOCS=ON
cmake --build build --target docs
```

**3. View** it — open `docs/api/html/index.html`, or serve it:
`python3 -m http.server 8000 --directory docs/api/html`.

**Deploy:** pushing to `main` triggers
[.github/workflows/docs.yml](.github/workflows/docs.yml), which publishes the
site to GitHub Pages at `https://<owner>.github.io/muto_link_cpp/`. See
[docs/documentation.md](docs/documentation.md) for enabling Pages and
troubleshooting (including the "account locked / billing" case).

---

## Reference tables

### Register map

| Register | Address | Purpose |
| --- | --- | --- |
| Torque ON | `0x26` | Enable torque on all servos |
| Torque OFF | `0x27` | Disable torque |
| Servo position | `0x40` | Move a servo (`[id, angle, speed_hi, speed_lo]`) |
| Servo angle read | `0x50` | Read servo angles (18-byte reply) |
| IMU fused angles | `0x60` | Roll/pitch/yaw + temperature (7-byte reply) |
| IMU raw 9-axis | `0x61` | Accel/gyro/mag (18-byte reply) |

### Servo angles

- **User range:** −90° … +90° (values outside are clamped).
- **On the wire:** signed 8-bit (−128 … +127); the library converts both ways.

### IMU scale factors

| Quantity | Scale | Full scale |
| --- | --- | --- |
| Angle | 1° = 100 LSB | — |
| Acceleration | 1 G = 8192 LSB | ±4 G |
| Angular rate | 1 °/s = 16.4 LSB | ±2000 °/s |
| Gravity constant | 9.80665 m/s² | — |

Magnetometer values are returned raw (no physical conversion is defined).

### Supported baud rates

`9600`, `19200`, `38400`, `57600`, **`115200`** (default), `230400`, `460800`.

For the complete, reimplement-it-yourself wire specification (frame anatomy,
worked checksum example, byte-by-byte IMU layouts), see
[docs/protocol.md](docs/protocol.md).

---

## Error handling

The library throws a small, typed exception hierarchy (see
[errors.hpp](include/muto_link/errors.hpp)):

```
std::runtime_error
  └── muto_link::Error
        ├── TransportError  ──► TimeoutError
        └── ProtocolError   ──► ValidationError
```

Catch at the precision you need; argument mistakes (e.g. an out-of-range servo
id) surface as `std::invalid_argument`, so catching `std::exception` covers
everything:

```cpp
try {
    driver.servoMove(5, 90, 1000);
} catch (const muto_link::TimeoutError& e) {
    // board did not answer in time
} catch (const muto_link::Error& e) {
    // any other library error
} catch (const std::exception& e) {
    // e.g. invalid servo id
}
```

---

## Platform support

| Platform | Status |
| --- | --- |
| Linux | ✅ Tested |
| macOS | ✅ Expected to work (POSIX serial API) |
| Windows | ⚠️ Not supported yet — `UsbSerial` uses POSIX `termios`/`select`. The upper layers are portable; a Windows transport (Win32 `COM` API) would be needed. |

---

## Documentation map

| Document | Read it when you want to… |
| --- | --- |
| [docs/getting-started.md](docs/getting-started.md) | Build for the first time and run a first program |
| [docs/architecture.md](docs/architecture.md) | Understand how the layers fit together |
| [docs/protocol.md](docs/protocol.md) | Learn (or reimplement) the wire protocol |
| [docs/bindings.md](docs/bindings.md) | Use the library from Python / Rust / Go |
| [docs/documentation.md](docs/documentation.md) | Install tools, build, view, and deploy the docs |
| [CONTRIBUTING.md](CONTRIBUTING.md) | Add a feature or fix a bug |
| [CHANGELOG.md](CHANGELOG.md) | See what changed between versions |
| Doxygen HTML (`docs/api/html`) | Browse the full API reference |

---

## License

To be defined by the project owners. Until a license file is added, treat this
code as "all rights reserved" by the author below and ask before redistributing.

## Author

**TEKBOT Robotics**, Bénin.

## Contributing

Contributions are welcome! Please read [CONTRIBUTING.md](CONTRIBUTING.md) for the
build/test workflow and the coding conventions used in this repository, then open
an issue or a pull request.
