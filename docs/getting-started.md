# Getting Started

This guide takes you from a fresh checkout to a running program that drives a
servo and reads the IMU of a **MUTO-rs** robot over a serial link.

For the design overview see [architecture.md](architecture.md); for the exact
byte format see [protocol.md](protocol.md); to call the library from other
languages see [bindings.md](bindings.md).

## Prerequisites

| Requirement | Notes |
| --- | --- |
| **CMake ≥ 3.16** | Build system generator. |
| **A C++17 compiler** | GCC or Clang. |
| **Linux (or a POSIX system)** | The `UsbSerial` transport uses POSIX `fcntl`/`termios`/`select`. **Not supported on Windows.** |
| **A MUTO-rs board on a serial port** | Only needed to run against real hardware; the tests run without it. |

### Serial device permissions

On Linux the USB-serial adapter shows up as `/dev/ttyUSB0` (FTDI/CP210x style)
or `/dev/ttyACM0` (CDC-ACM style). These devices are usually owned by the
`dialout` group, so a regular user gets **"Permission denied"** until they are
added to it:

```bash
sudo usermod -aG dialout "$USER"
# then log out and back in (or reboot) for the new group to take effect
groups   # verify "dialout" now appears
```

You can confirm the current permissions with:

```bash
ls -l /dev/ttyUSB0        # e.g. crw-rw---- 1 root dialout ...
```

If you need a stable name or fixed permissions across reboots, add a udev rule
(optional). Create `/etc/udev/rules.d/99-muto.rules`:

```
SUBSYSTEM=="tty", ATTRS{idVendor}=="XXXX", ATTRS{idProduct}=="YYYY", MODE="0660", GROUP="dialout", SYMLINK+="muto"
```

Replace `XXXX`/`YYYY` with the values from `lsusb`, then reload:

```bash
sudo udevadm control --reload-rules && sudo udevadm trigger
```

## Clone and build

```bash
git clone <repository-url> muto_link_cpp
cd muto_link_cpp

cmake -S . -B build
cmake --build build
```

This produces the shared library `build/libmuto_link_cpp_lib.so` plus the test
and example executables (both enabled by default).

### Build options

| Option | Default | Effect |
| --- | --- | --- |
| `-DMUTO_LINK_CPP_BUILD_TESTS=ON` | `ON` | Build the unit tests. |
| `-DMUTO_LINK_CPP_BUILD_EXAMPLES=ON` | `ON` | Build the example programs. |

Example, a library-only release build:

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release \
      -DMUTO_LINK_CPP_BUILD_TESTS=OFF -DMUTO_LINK_CPP_BUILD_EXAMPLES=OFF
cmake --build build
```

## Run the tests

The tests use `FakeTransport` and need **no hardware**:

```bash
ctest --test-dir build
# or:  cd build && ctest --output-on-failure
```

You should see three suites pass: `protocol_tests`, `driver_tests`, and
`sensor_tests`.

## Identify the serial port

Plug in the robot, then find its device node:

```bash
ls /dev/ttyUSB* /dev/ttyACM* 2>/dev/null
```

To see which node just appeared and confirm the driver bound correctly:

```bash
dmesg | tail -n 20        # look for "ttyUSB0" / "ttyACM0" and the adapter name
```

Use the resulting path (for example `/dev/ttyUSB0`) wherever a `port` argument
is expected below.

## First program: move a servo

Save as `servo_demo.cpp`. It mirrors the shipped
[servo_quickstart.cpp](../examples/servo_quickstart.cpp).

```cpp
#include <iostream>
#include <memory>
#include <string>

#include "muto_link/driver.hpp"
#include "muto_link/transport.hpp"

int main(int argc, char** argv) {
    const std::string port = (argc > 1) ? argv[1] : "/dev/ttyUSB0";

    try {
        // 1. Create a transport and hand ownership to the driver.
        auto transport = std::make_unique<muto_link::UsbSerial>(port);   // 115200 baud
        muto_link::Driver driver(std::move(transport));

        // 2. Open the serial link.
        driver.open();

        // 3. Enable torque, then move servo 5 to +90 degrees at speed 400.
        driver.torqueOn();
        driver.servoMove(/*servo_id=*/5, /*angle_deg=*/90, /*speed=*/400);

        // 4. Read the position back, parsed to degrees.
        const int16_t angle = driver.readServoAngleDeg(/*servo_id=*/5);
        std::cout << "Servo 5 position: " << angle << " deg\n";

        driver.close();
        return 0;
    } catch (const std::exception& e) {
        std::cerr << "Error: " << e.what() << '\n';
        return 1;
    }
}
```

Servo IDs must be `1`–`18`; the angle is clamped to `[-90, +90]`; `speed` is a
`uint16` where `0` is fastest and `65535` is slowest.

## First program: read the IMU

Save as `imu_demo.cpp`. It uses `Sensor`, which extends `Driver`.

```cpp
#include <iostream>
#include <memory>
#include <string>

#include "muto_link/sensor.hpp"
#include "muto_link/transport.hpp"

int main(int argc, char** argv) {
    const std::string port = (argc > 1) ? argv[1] : "/dev/ttyUSB0";

    try {
        auto transport = std::make_unique<muto_link::UsbSerial>(port);
        muto_link::Sensor sensor(std::move(transport));
        sensor.open();

        // Fused Euler angles already converted to degrees, plus temperature.
        const auto angles = sensor.getImuAngleDegrees();
        std::cout << "Roll: "  << angles.roll
                  << "  Pitch: " << angles.pitch
                  << "  Yaw: "   << angles.yaw
                  << "  Temp: "  << static_cast<int>(angles.temperature_c) << " C\n";

        // Raw 9-axis data, converted on demand with the static helpers.
        const auto raw = sensor.getRawImuData();
        std::cout << "Accel Z: " << muto_link::Sensor::toMs2(raw.accel_z) << " m/s^2\n";
        std::cout << "Gyro X:  " << muto_link::Sensor::toDegPerSec(raw.gyro_x) << " deg/s\n";

        sensor.close();
        return 0;
    } catch (const std::exception& e) {
        std::cerr << "Error: " << e.what() << '\n';
        return 1;
    }
}
```

### Compiling your own program

**Against the build tree** (quickest for local work):

```bash
g++ -std=c++17 -I include servo_demo.cpp \
    -L build -lmuto_link_cpp_lib -o servo_demo
LD_LIBRARY_PATH=build ./servo_demo /dev/ttyUSB0
```

**Against an installed copy**, via CMake (see below for the install step). In
your project's `CMakeLists.txt`:

```cmake
find_package(muto_link_cpp REQUIRED)
add_executable(app servo_demo.cpp)
target_link_libraries(app PRIVATE muto_link::muto_link_cpp_lib)
```

## Build and run the shipped examples

With `-DMUTO_LINK_CPP_BUILD_EXAMPLES=ON` (the default), the build produces:

| Executable | Source | What it does |
| --- | --- | --- |
| `muto_link_cpp_servo_quickstart` | [servo_quickstart.cpp](../examples/servo_quickstart.cpp) | Move a servo and read it back. |
| `muto_link_cpp_servo_test` | [servo_test.cpp](../examples/servo_test.cpp) | Servo exercise / sweep. |
| `muto_link_cpp_imu_raw_loop` | [imu_raw_loop.cpp](../examples/imu_raw_loop.cpp) | Continuously print IMU telemetry. |
| `muto_link_cpp_imu_raw_loop_loader` | [imu_raw_loop_loader.cpp](../examples/imu_raw_loop_loader.cpp) | Same, but loads the `.so` via `dlopen` and the C API. |

Each accepts the serial port as its first argument (default `/dev/ttyUSB0`):

```bash
./build/muto_link_cpp_servo_quickstart /dev/ttyUSB0
./build/muto_link_cpp_imu_raw_loop     /dev/ttyUSB0     # Ctrl+C to stop
```

The loader additionally takes the library path as its **first** argument and the
port as its second (defaults: `./build/libmuto_link_cpp_lib.so` and
`/dev/ttyUSB0`):

```bash
./build/muto_link_cpp_imu_raw_loop_loader ./build/libmuto_link_cpp_lib.so /dev/ttyUSB0
```

There is also a Python client, [imu_raw_loop_py.py](../examples/imu_raw_loop_py.py),
documented in [bindings.md](bindings.md).

## Installing the library

```bash
cmake --install build --prefix /your/prefix
```

This installs the headers, the shared library, and a CMake package config so
consumers can `find_package(muto_link_cpp REQUIRED)` and link
`muto_link::muto_link_cpp_lib` (see the CMake snippet above). If you install to a
non-standard prefix, point CMake at it with
`-DCMAKE_PREFIX_PATH=/your/prefix`.

## Troubleshooting

| Symptom | Likely cause | Fix |
| --- | --- | --- |
| `Permission denied` opening the port | User not in `dialout` | `sudo usermod -aG dialout "$USER"`, then re-login. |
| `No such file or directory` | Wrong device path / not plugged in | Re-check with `ls /dev/ttyUSB* /dev/ttyACM*` and `dmesg`. |
| `error while loading shared libraries: libmuto_link_cpp_lib.so` | Loader can't find the `.so` | Run with `LD_LIBRARY_PATH=build`, or install the library. |
| Empty reads / `TimeoutError` / "response too short" | Nothing replied in time | Confirm the board is powered and on the right port; increase `DriverOptions::read_timeout_sec`; check wiring. |
| Garbage bytes / checksum failures | Wrong baud rate | Use a supported baud (default 115200) matching the board; see the supported list below. |
| `UsbSerial unsupported baud rate` | Baud not in the supported set | Pick one of the supported bauds. |
| `UsbSerial port cannot be empty` | Empty port string | Pass a valid device path. |

**Supported baud rates:** `9600, 19200, 38400, 57600, 115200, 230400, 460800`
(`460800` is platform-dependent). The `UsbSerial` default is `115200`.

### Tuning timeouts and retries

If startup handshakes are flaky, pass a `DriverOptions` to the constructor:

```cpp
muto_link::DriverOptions opts;
opts.read_timeout_sec = 0.05;  // must be > 0
opts.retry_count      = 2;     // forced to >= 1
opts.validate_checksum = true;

muto_link::Sensor sensor(std::move(transport), opts);
```

For reference, the C API's `muto_create_usb` uses `read_timeout_sec = 0.015` and
`retry_count = 2`.
