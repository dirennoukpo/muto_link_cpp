# Contributing to MUTO Link C++

Thank you for helping improve **MUTO Link C++**, the C++17 library for
controlling the MUTO-rs robot over a serial link. This guide covers how to
build, test, and extend the codebase, and the conventions the project actually
follows.

Before diving in, skim the design docs so your change fits the existing
structure:

- [docs/architecture.md](docs/architecture.md) — the four-layer design.
- [docs/protocol.md](docs/protocol.md) — the wire format.
- [docs/getting-started.md](docs/getting-started.md) — build & run basics.

## Building and testing

```bash
cmake -S . -B build
cmake --build build
ctest --test-dir build          # or: cd build && ctest --output-on-failure
```

Tests run entirely against `FakeTransport` and need **no hardware**. Please make
sure `cmake --build build` is warning-clean and `ctest` is green before opening a
pull request.

Useful toggles:

| Option | Default | Purpose |
| --- | --- | --- |
| `-DMUTO_LINK_CPP_BUILD_TESTS=ON` | `ON` | Build the unit tests. |
| `-DMUTO_LINK_CPP_BUILD_EXAMPLES=ON` | `ON` | Build the example programs. |

## Coding conventions

These are observed throughout the current sources; match them.

### Language and structure

- **C++17**, no compiler extensions (`CMAKE_CXX_EXTENSIONS OFF`).
- Everything lives in the single namespace `muto_link` (test helpers live in
  `test_support`).
- Public headers go in `include/muto_link/`; implementations in `src/`.
- Keep the layering intact: `Transport` → `Protocol` → `Driver` → `Sensor`. A
  higher layer must not reach around a lower one.

### Naming

| Kind | Style | Examples |
| --- | --- | --- |
| Types (classes, structs, enums) | `PascalCase` | `Driver`, `UsbSerial`, `IMUAngleData`, `Instruction` |
| Methods / functions | `camelCase` | `servoMove`, `buildFrame`, `getImuAngle`, `toDegPerSec` |
| Private/protected data members | trailing underscore | `fd_`, `transport_`, `options_`, `port_`, `baud_` |
| Constants (`static constexpr`) | `k`-prefixed | `kHeader1`, `kTail2`, `kMaxData`, `kRegTorque`, `kRegServoPosition`, `kAccelScale`, `kGyroScale` |
| Local variables / parameters | `snake_case` | `servo_id`, `angle_deg`, `read_timeout_sec` |

### Idioms

- **RAII everywhere.** Resources are acquired in constructors / `open()` and
  released in destructors / `close()`. `close()` must be safe to call more than
  once (see `UsbSerial::close`).
- **Ownership via `std::unique_ptr`.** `Driver`/`Sensor` own their transport as
  `std::unique_ptr<Transport>` and take it by value in the constructor
  (`std::move`). Do not expose owned resources publicly.
- **Typed exceptions.** Use the hierarchy in
  [errors.hpp](include/muto_link/errors.hpp):

  ```
  std::runtime_error
     └── Error
          ├── TransportError → TimeoutError
          └── ProtocolError  → ValidationError
  ```

  Throw `TimeoutError`/`ValidationError`/`ProtocolError`/`TransportError` for
  communication and framing problems. Use the standard `std::invalid_argument`
  for programmer errors such as an out-of-range `servo_id`, an unsupported
  instruction, or oversized data.
- **Export annotations.** Every public symbol (class, struct, free function,
  C API entry) is annotated with `MUTO_LINK_API`
  ([export.hpp](include/muto_link/export.hpp)). The library builds with hidden
  visibility, so an un-annotated public symbol will not be exported. Add
  `MUTO_LINK_API` to anything meant to be part of the public ABI.
- **Doxygen comments in English.** Public APIs carry `@brief`/`@param`/`@return`/
  `@throws` Doxygen blocks. New and updated public APIs should be documented in
  **English**. (Some older comments are in French; converting them to English as
  you touch them is welcome.)
- Prefer `const`, fixed-width integer types (`uint8_t`, `int16_t`, …), and
  `std::vector<uint8_t>` for byte buffers, consistent with the existing code.

## How to add a new register or command

The layers make this a small, mechanical change. Suppose you are adding a new
board command.

1. **Pick the register address.** Add a `static constexpr uint8_t kRegXxx = …;`
   to `Driver` (or `Sensor`) alongside the existing register constants in
   [driver.hpp](include/muto_link/driver.hpp) /
   [sensor.hpp](include/muto_link/sensor.hpp). Record it in the register-map
   table in [docs/protocol.md](docs/protocol.md).

2. **Build the frame with `Protocol`.** In your new method, construct the frame
   with `Protocol::buildFrame(Instruction::Write | Read, kRegXxx, data)`. Use
   `Protocol::packUint16BE` for 16-bit fields. Never hand-assemble frame bytes —
   go through `Protocol` so framing and checksums stay correct.

   - For a **write** command: build the frame and send it. The high-level
     helper `Driver::write(address, data)` adds the retry loop; simple
     fire-and-forget commands (like `torqueOn`) may call `transport_->write`
     directly, matching the existing style.
   - For a **read** command: call `Driver::read(address, request_data)`. It
     handles the request/response handshake, timeout, validation, retries, and
     returns just the payload. Then parse the payload (e.g. with
     `Protocol::unpackUint16BE`) and validate its length.

3. **Add the public method.** Declare it in the header with a Doxygen comment,
   annotate the enclosing type with `MUTO_LINK_API`, and implement it in the
   matching `.cpp`. IMU-style features belong on `Sensor`; servo/generic
   register features belong on `Driver`.

4. **Add a unit test with `FakeTransport`.** In the relevant test file, set
   `FakeTransport::next_read` to a hand-built reply frame, call your method, and
   assert on `last_write` (the frame you emitted) and the parsed result. This is
   how the whole command path is validated without hardware.

## Tests

- Tests use plain `<cassert>` — a helper is a `static void` function full of
  `assert(...)`, called from `main()`, which returns `0`. No external test
  framework.
- Each test binary is registered with CTest in [CMakeLists.txt](CMakeLists.txt):
  `protocol_tests` (`tests/test_protocol.cpp`), `driver_tests`
  (`tests/test_driver.cpp`), `sensor_tests` (`tests/test_sensor.cpp`).
- To **add** tests: extend the relevant existing file with a new
  `static void test_...()` and call it from `main()`. To add a **new** suite,
  create `tests/test_xxx.cpp`, then in `CMakeLists.txt` add an `add_executable`
  linking `muto_link_cpp_lib` and an `add_test(NAME xxx_tests COMMAND …)`.
- Drive `Driver`/`Sensor` through `FakeTransport`
  ([tests/test_support.hpp](tests/test_support.hpp)); never require a real serial
  device in a unit test.

## Pull request checklist

- [ ] `cmake --build build` completes cleanly (no new warnings).
- [ ] `ctest --test-dir build` passes, including a new test for new behavior.
- [ ] New/changed public APIs have English Doxygen comments and `MUTO_LINK_API`.
- [ ] Naming, RAII, ownership, and error-type conventions above are followed.
- [ ] Relevant docs are updated ([docs/protocol.md](docs/protocol.md) for new
      registers, [docs/architecture.md](docs/architecture.md) for structural
      changes) and [CHANGELOG.md](CHANGELOG.md) has an entry under
      `## [Unreleased]`.
- [ ] Commits are focused and messages describe the "why".

## Commit and changelog

Record user-visible changes in [CHANGELOG.md](CHANGELOG.md) under
`## [Unreleased]`, following the Keep a Changelog categories (`Added`,
`Changed`, `Fixed`, …) and Semantic Versioning.
