# Language Bindings (C API / FFI)

MUTO Link C++ ships a flat **C API** so the library can be driven from any
language with a foreign-function interface — Python (`ctypes`/`cffi`), Rust
(`bindgen`/`libloading`), Go (cgo), and so on. The C API is declared in
[c_api.h](../include/muto_link/c_api.h) and implemented in
[c_api.cpp](../src/c_api.cpp).

Internally each handle wraps a `Sensor` (which extends `Driver`), so a single
handle can drive servos **and** read the IMU. See
[architecture.md](architecture.md) for the layering and
[protocol.md](protocol.md) for the wire format.

## The C header

```c
typedef struct muto_handle muto_handle;   // opaque

typedef struct muto_imu_angles {
    float   roll;            // degrees
    float   pitch;           // degrees
    float   yaw;             // degrees
    uint8_t temperature_c;   // degrees Celsius
} muto_imu_angles;

typedef struct muto_raw_imu_data {
    uint16_t accel_x, accel_y, accel_z;   // raw LSB (interpret as signed int16)
    uint16_t gyro_x,  gyro_y,  gyro_z;    // raw LSB
    uint16_t mag_x,   mag_y,   mag_z;     // raw LSB
} muto_raw_imu_data;

muto_handle* muto_create_usb(const char* port, int baud);
int          muto_open(muto_handle* handle);
int          muto_close(muto_handle* handle);
int          muto_torque_on(muto_handle* handle);
int          muto_torque_off(muto_handle* handle);
int          muto_servo_move(muto_handle* handle, uint8_t id, int16_t angle, uint16_t speed);
int          muto_read_servo_angle_deg(muto_handle* handle, uint8_t id, int16_t* out_angle_deg);
int          muto_get_imu_angles(muto_handle* handle, muto_imu_angles* out);
int          muto_get_raw_imu_data(muto_handle* handle, muto_raw_imu_data* out);
const char*  muto_last_error(muto_handle* handle);
void         muto_destroy(muto_handle* handle);
```

## Conventions

### Handle lifecycle

```
muto_create_usb(port, baud)   ->  muto_handle*   (NULL on failure)
        |
     muto_open(h)             ->  open the serial link
        |
     ... muto_servo_move / muto_get_imu_angles / ... ...
        |
     muto_close(h)            ->  close the serial link
        |
     muto_destroy(h)          ->  free the handle
```

- `muto_create_usb` returns `NULL` if construction fails (for example an empty
  port or an unsupported baud). It builds a `Sensor` internally with
  `read_timeout_sec = 0.015`, `retry_count = 2`, and `validate_checksum = true`.
- Always call `muto_destroy` to free the handle. Calling `muto_close` before
  `muto_destroy` is good practice (the destructor also releases the port, but
  closing explicitly makes shutdown deterministic).

### Return values and error strings

Every `int`-returning function uses:

| Return | Meaning |
| --- | --- |
| `0` | Success. |
| `-1` | Failure — call `muto_last_error(handle)` for a human-readable message. |

`muto_last_error` returns a NUL-terminated C string owned by the handle; copy it
if you need it after the next call. `muto_create_usb` is the exception: it
signals failure by returning `NULL` (there is no handle yet to hold an error
string).

## Python (ctypes)

A complete, working client ships as
[imu_raw_loop_py.py](../examples/imu_raw_loop_py.py); run it with:

```bash
python3 examples/imu_raw_loop_py.py ./build/libmuto_link_cpp_lib.so /dev/ttyUSB0
```

The essential pattern — load the `.so`, declare signatures, then move a servo
and read the IMU:

```python
import ctypes

class MutoImuAngles(ctypes.Structure):
    _fields_ = [
        ("roll", ctypes.c_float),
        ("pitch", ctypes.c_float),
        ("yaw", ctypes.c_float),
        ("temperature_c", ctypes.c_uint8),
    ]

lib = ctypes.CDLL("./build/libmuto_link_cpp_lib.so")

# Declare argument/return types (do this for every function you call).
lib.muto_create_usb.argtypes = [ctypes.c_char_p, ctypes.c_int]
lib.muto_create_usb.restype  = ctypes.c_void_p
lib.muto_open.argtypes  = [ctypes.c_void_p]; lib.muto_open.restype  = ctypes.c_int
lib.muto_close.argtypes = [ctypes.c_void_p]; lib.muto_close.restype = ctypes.c_int
lib.muto_torque_on.argtypes = [ctypes.c_void_p]; lib.muto_torque_on.restype = ctypes.c_int
lib.muto_servo_move.argtypes = [ctypes.c_void_p, ctypes.c_uint8, ctypes.c_int16, ctypes.c_uint16]
lib.muto_servo_move.restype  = ctypes.c_int
lib.muto_get_imu_angles.argtypes = [ctypes.c_void_p, ctypes.POINTER(MutoImuAngles)]
lib.muto_get_imu_angles.restype  = ctypes.c_int
lib.muto_last_error.argtypes = [ctypes.c_void_p]; lib.muto_last_error.restype = ctypes.c_char_p
lib.muto_destroy.argtypes = [ctypes.c_void_p]; lib.muto_destroy.restype = None

def check(handle, rc, what):
    if rc != 0:
        msg = lib.muto_last_error(handle) or b""
        raise RuntimeError(f"{what}: {msg.decode('utf-8', 'replace')}")

handle = lib.muto_create_usb(b"/dev/ttyUSB0", 115200)
if not handle:
    raise RuntimeError("muto_create_usb failed")
try:
    check(handle, lib.muto_open(handle), "open")

    # Servo: enable torque and move servo 5 to +90 deg at speed 400.
    check(handle, lib.muto_torque_on(handle), "torque_on")
    check(handle, lib.muto_servo_move(handle, 5, 90, 400), "servo_move")

    # IMU: read fused Euler angles (already in degrees).
    angles = MutoImuAngles()
    check(handle, lib.muto_get_imu_angles(handle, ctypes.byref(angles)), "get_imu_angles")
    print(f"Roll={angles.roll:.2f} Pitch={angles.pitch:.2f} "
          f"Yaw={angles.yaw:.2f} Temp={angles.temperature_c}C")
finally:
    lib.muto_close(handle)
    lib.muto_destroy(handle)
```

> **ctypes tip.** Declare the opaque handle as `c_void_p`. If you leave it as the
> default `c_int`, a 64-bit pointer gets truncated and the call crashes. The raw
> IMU struct (`muto_raw_imu_data`) mirrors the header field-for-field — nine
> `c_uint16` members — and you convert each with the same
> `int16 / scale` formulas the library uses (see
> [protocol.md](protocol.md#unit-conversions)).

## Rust (high level)

Two common approaches:

- **`bindgen` + link the shared library.** Generate bindings from
  `c_api.h`, then link `muto_link_cpp_lib`:

  ```rust
  // build.rs
  // println!("cargo:rustc-link-lib=dylib=muto_link_cpp_lib");
  // println!("cargo:rustc-link-search=native=/path/to/build");
  extern "C" {
      fn muto_create_usb(port: *const std::os::raw::c_char, baud: i32) -> *mut std::ffi::c_void;
      fn muto_open(h: *mut std::ffi::c_void) -> i32;
      fn muto_servo_move(h: *mut std::ffi::c_void, id: u8, angle: i16, speed: u16) -> i32;
      fn muto_destroy(h: *mut std::ffi::c_void);
  }
  ```

- **`libloading`** to `dlopen` the `.so` at runtime (no link-time dependency),
  resolving each symbol by name — the runtime analogue of the loader pattern
  below.

Wrap the raw handle in a struct whose `Drop` calls `muto_close` then
`muto_destroy`, and translate a `-1` return into an `Err` carrying the
`muto_last_error` string.

## Go (cgo, high level)

Use cgo to include the header and link the library:

```go
/*
#cgo LDFLAGS: -L${SRCDIR}/build -lmuto_link_cpp_lib
#include "muto_link/c_api.h"
*/
import "C"

h := C.muto_create_usb(C.CString("/dev/ttyUSB0"), 115200)
if h == nil { panic("muto_create_usb failed") }
defer C.muto_destroy(h)
if C.muto_open(h) != 0 { /* C.GoString(C.muto_last_error(h)) */ }
C.muto_servo_move(h, 5, 90, 400)
```

Set `CGO_CFLAGS`/`CGO_LDFLAGS` (or the `#cgo` directives) so the compiler finds
`c_api.h` and the `.so`, and ensure the library is on the runtime search path.

## The dlopen loader pattern

For a link-time-decoupled C/C++ client, load the `.so` at runtime and resolve
each symbol with `dlsym`. The shipped
[imu_raw_loop_loader.cpp](../examples/imu_raw_loop_loader.cpp) is a full example
(built as `muto_link_cpp_imu_raw_loop_loader`, which links `dl` on Linux):

```cpp
#include <dlfcn.h>
#include "muto_link/c_api.h"

using CreateUsbFn = muto_handle* (*)(const char*, int);
using OpenFn      = int (*)(muto_handle*);
using DestroyFn   = void (*)(muto_handle*);

void* lib = dlopen("./build/libmuto_link_cpp_lib.so", RTLD_NOW | RTLD_LOCAL);
auto create = reinterpret_cast<CreateUsbFn>(dlsym(lib, "muto_create_usb"));
auto open   = reinterpret_cast<OpenFn>(dlsym(lib, "muto_open"));
auto destroy= reinterpret_cast<DestroyFn>(dlsym(lib, "muto_destroy"));

muto_handle* h = create("/dev/ttyUSB0", 115200);
if (h && open(h) == 0) {
    // ... call the resolved function pointers ...
}
destroy(h);
dlclose(lib);
```

Run the shipped loader with the library path first, then the port:

```bash
./build/muto_link_cpp_imu_raw_loop_loader ./build/libmuto_link_cpp_lib.so /dev/ttyUSB0
```

## Symbol visibility note

The library is built with hidden visibility by default; the C API functions are
exported because they are annotated with `MUTO_LINK_API`
([export.hpp](../include/muto_link/export.hpp)). This keeps the exported ABI
surface limited to the intended C entry points, which is exactly what FFI
consumers resolve via link-time symbols or `dlsym`.
