# Wire Protocol Reference

This is the definitive reference for the MUTO serial protocol as implemented by
MUTO Link C++. It is precise enough to reimplement the protocol in another
language. The canonical implementation is
[protocol.cpp](../src/protocol.cpp) / [protocol.hpp](../include/muto_link/protocol.hpp).

All multi-byte integers on the wire are **big-endian** (most significant byte
first). All values below are hexadecimal unless stated otherwise.

## Frame anatomy

Every message — request or response — has the same shape:

```
[0x55][0x00]  [LEN]  [INSTR]  [ADDR]  [DATA...]  [CHK]  [0x00][0xAA]
 header        <----------- payload ----------->  chk    tail
```

| Field | Size | Value / meaning |
| --- | --- | --- |
| Header | 2 bytes | Always `0x55 0x00`. |
| `LEN` | 1 byte | Total frame length in bytes (see below). |
| `INSTR` | 1 byte | Instruction: `Write`=0x01, `Read`=0x02, `Reply`=0x12. |
| `ADDR` | 1 byte | Target register address (0–255). |
| `DATA` | 0–250 bytes | Command/response payload. `Protocol::kMaxData = 250`. |
| `CHK` | 1 byte | Checksum over the payload (see [Checksum](#checksum)). |
| Tail | 2 bytes | Always `0x00 0xAA`. |

### Byte-offset layout (for a frame carrying N data bytes)

| Offset | Field |
| --- | --- |
| 0 | `0x55` (header 1) |
| 1 | `0x00` (header 2) |
| 2 | `LEN` |
| 3 | `INSTR` |
| 4 | `ADDR` |
| 5 … 5+N−1 | `DATA[0] … DATA[N−1]` |
| 5+N | `CHK` |
| 6+N | `0x00` (tail 1) |
| 7+N | `0xAA` (tail 2) |

### The LEN field

`LEN` equals the **total frame length**:

```
LEN = DATA.size() + 8
```

The `+ 8` accounts for: 1 (`LEN`) + 1 (`INSTR`) + 1 (`ADDR`) + 1 (`CHK`)
+ 2 (header) + 2 (tail) = 8 non-data bytes. Equivalently, the total frame is
`N + 8` bytes for `N` data bytes, and `LEN` names that same number.

> **Note.** `LEN` is a single byte, so a complete frame must be ≤ 255 bytes; in
> practice `DATA` is far smaller than the `kMaxData = 250` ceiling.

### The payload

The **payload** — the input to the checksum — is the run of bytes between the
header and the checksum:

```
payload = [LEN, INSTR, ADDR, DATA[0], ..., DATA[N-1]]
```

It includes `LEN`, `INSTR`, and `ADDR`, but **not** the header, the checksum, or
the tail.

## Instruction set

```cpp
enum class Instruction : uint8_t {
    Write = 0x01,   // host -> board: write a register
    Read  = 0x02,   // host -> board: request a register's value
    Reply = 0x12,   // board -> host: response to a Read
};
```

`buildFrame` throws `std::invalid_argument` if `INSTR` is none of these three
values.

## Checksum

The checksum is a one-byte value computed over the payload:

```
sum = (LEN + INSTR + ADDR + DATA[0] + ... + DATA[N-1])   // ordinary integer sum
CHK = 255 - (sum mod 256)
```

Reference implementation:

```cpp
uint8_t checksum(const std::vector<uint8_t>& payload) {
    uint16_t sum = 0;
    for (uint8_t b : payload) sum += b;
    return static_cast<uint8_t>(255 - (sum % 256));
}
```

### Worked example — a torque-on frame

`torqueOn()` writes register `0x26` with a single data byte `0x00`
(`INSTR = Write = 0x01`).

1. `DATA = [0x00]`, so `LEN = 1 + 8 = 9` (`0x09`).
2. `payload = [0x09, 0x01, 0x26, 0x00]`.
3. `sum = 0x09 + 0x01 + 0x26 + 0x00 = 9 + 1 + 38 + 0 = 48`.
4. `48 mod 256 = 48`, so `CHK = 255 − 48 = 207 = 0xCF`.
5. Full frame:

```
55 00 09 01 26 00 CF 00 AA
```

The total frame is 9 bytes, which matches `LEN = 0x09`. `torqueOff()` is
identical but targets register `0x27`.

## Frame validation

`validateFrame(frame)` returns `true` only if **all** of the following hold:

1. `frame.size() >= 7` (minimum: 2 header + `LEN` + `INSTR` + `ADDR` + `CHK` +
   2 tail, with zero data bytes).
2. `frame[0] == 0x55` and `frame[1] == 0x00` (header).
3. `frame[size-2] == 0x00` and `frame[size-1] == 0xAA` (tail).
4. `frame[2] == frame.size()` (declared `LEN` equals actual length).
5. `checksum(frame[2 .. size-4]) == frame[size-3]` (the payload runs from `LEN`
   through the last data byte; the checksum byte sits at `size-3`).

The `Driver::read()` path performs its own equivalent header/length/tail checks
as it streams the frame in and then calls `validateFrame` for the checksum step
when `DriverOptions::validate_checksum` is enabled.

## 16-bit big-endian helpers

```
packUint16BE(v)   -> [ (v >> 8) & 0xFF , v & 0xFF ]     // [MSB, LSB]
unpackUint16BE(b) ->  (b[0] << 8) | b[1]
```

Example: `packUint16BE(0x1234) = [0x12, 0x34]`; `unpackUint16BE([0x12,0x34]) =
0x1234`. `unpackUint16BE` throws `std::invalid_argument` if given fewer than 2
bytes.

## Register map

| Register | Address | Direction | Request DATA | Response DATA | Meaning |
| --- | --- | --- | --- | --- | --- |
| Torque ON | `0x26` | Write | `{0x00}` | — | Enable torque on all servos. |
| Torque OFF | `0x27` | Write | `{0x00}` | — | Disable torque on all servos. |
| Servo position | `0x40` | Write | `[id, angle_byte, speed_hi, speed_lo]` | — | Move a servo. |
| Servo angle read | `0x50` | Read | `{servo_id}` | 18 bytes | Read all servo angles (one byte each). |
| IMU fused angles | `0x60` | Read | `{0x07}` | 7 bytes | Roll/Pitch/Yaw + temperature. |
| IMU raw 9-axis | `0x61` | Read | `{0x12}` (=18) | 18 bytes | Accel + gyro + mag, raw. |

The read requests send the expected response length as their single data byte
(`0x07` = 7 for angles, `0x12` = 18 for raw IMU).

## Servo positioning (register 0x40)

### Command data

The `DATA` for a servo-move `Write` is four bytes:

| Byte | Field |
| --- | --- |
| 0 | `servo_id` (1–18) |
| 1 | `angle_byte` (signed 8-bit angle, stored as its low byte / two's complement) |
| 2 | `speed_hi` (speed MSB) |
| 3 | `speed_lo` (speed LSB) |

`servo_id` outside 1–18 raises `std::invalid_argument`. `speed` is a `uint16`
sent big-endian; by convention **0 = maximum speed** and **65535 = minimum
speed**.

### Angle → byte conversion

The user-facing angle is in degrees, clamped to `[-90, +90]`, then mapped to a
signed 8-bit protocol value:

```
if angle >= 0:  protocol = round(angle * 127 / 90)     // 0 .. +127
if angle <  0:  protocol = round(angle * 128 / 90)     // -128 .. -1
angle_byte = protocol & 0xFF                            // two's-complement low byte
```

The reference implementation performs the rounding with integer arithmetic
(`(angle*127 + 45)/90` for non-negative, `(angle*128 - 45)/90` for negative,
truncating toward zero).

Worked examples:

| Input angle | Formula | protocol value | `angle_byte` |
| --- | --- | --- | --- |
| `+90°` | round(90·127/90) = 127 | 127 | `0x7F` |
| `+45°` | round(45·127/90) = 64 | 64 | `0x40` |
| `0°` | 0 | 0 | `0x00` |
| `−45°` | round(−45·128/90) = −64 | −64 | `0xC0` |
| `−90°` | round(−90·128/90) = −128 | −128 | `0x80` |

Example — move servo 5 to `+90°` at speed 400 (`0x0190`):

```
DATA  = [0x05, 0x7F, 0x01, 0x90]
LEN   = 4 + 8 = 12 (0x0C)
payload = [0x0C, 0x01, 0x40, 0x05, 0x7F, 0x01, 0x90]
sum   = 0x0C+0x01+0x40+0x05+0x7F+0x01+0x90 = 354 -> 354 mod 256 = 98 (0x62)
CHK   = 255 - 98 = 157 (0x9D)
frame = 55 00 0C 01 40 05 7F 01 90 9D 00 AA
```

### Byte → angle conversion (reading back)

`readServoAngleDeg(id)` reads the 18-byte servo response (register `0x50`),
takes `byte[id − 1]`, reinterprets it as signed (`value > 127 ? value − 256 :
value`), and converts back to degrees:

```
if protocol < 0:  angle_deg = round( protocol / 128 * 90 )
else:             angle_deg = round( protocol / 127 * 90 )
```

`readServoAngle(id)` returns the whole raw 18-byte vector (index 0 → servo 1)
without parsing.

## IMU responses

### Fused angles — register 0x60 (7-byte payload)

Request `DATA = {0x07}`. The response payload is 7 bytes:

| Offset | Field | Encoding |
| --- | --- | --- |
| 0–1 | `roll` | uint16 big-endian (raw LSB) |
| 2–3 | `pitch` | uint16 big-endian (raw LSB) |
| 4–5 | `yaw` | uint16 big-endian (raw LSB) |
| 6 | `temperature` | uint8, °C |

Each raw angle is interpreted as a **signed** `int16`; `getImuAngle()` returns
the raw values, `getImuAngleDegrees()` applies `toDegrees` (below).

The full `Reply` frame carrying this payload has `LEN = 7 + 8 = 15` (`0x0F`) and
looks like:

```
55 00 0F 12 60  R_hi R_lo P_hi P_lo Y_hi Y_lo TEMP  CHK 00 AA
```

### Raw 9-axis — register 0x61 (18-byte payload)

Request `DATA = {0x12}` (18). The response payload is 18 bytes, three axes each
for accelerometer, gyroscope, and magnetometer, in this order:

| Offset | Field | Encoding |
| --- | --- | --- |
| 0–1 | `accel_x` | uint16 BE (raw LSB) |
| 2–3 | `accel_y` | uint16 BE |
| 4–5 | `accel_z` | uint16 BE |
| 6–7 | `gyro_x` | uint16 BE |
| 8–9 | `gyro_y` | uint16 BE |
| 10–11 | `gyro_z` | uint16 BE |
| 12–13 | `mag_x` | uint16 BE |
| 14–15 | `mag_y` | uint16 BE |
| 16–17 | `mag_z` | uint16 BE |

Every axis is reinterpreted as a signed `int16` for physical conversion.

### Unit conversions

All conversions interpret the raw 16-bit value as a signed `int16`:

| Function | Formula | Result unit |
| --- | --- | --- |
| `toDegrees(raw)` | `int16(raw) / 100` | degrees |
| `toG(raw)` | `int16(raw) / 8192` | g |
| `toMs2(raw)` | `toG(raw) * 9.80665` | m/s² |
| `toDegPerSec(raw)` | `int16(raw) / 16.4` | °/s |

Scale constants (from [sensor.hpp](../include/muto_link/sensor.hpp)):

| Constant | Value | Meaning |
| --- | --- | --- |
| `kGravityMs2` | `9.80665` | standard gravity (m/s²) |
| `kAccelScale` | `8192` | 1 g = 8192 LSB (±4 g full-scale) |
| `kGyroScale` | `16.4` | 1 °/s = 16.4 LSB (±2000 °/s full-scale) |
| `kAngleScale` | `100` | 1° = 100 LSB |

The **magnetometer** has no physical conversion; `getImuPhysical()` returns its
axes as raw signed values cast to `float`.

## Read transaction / handshake

A read is a strict request/response exchange driven by `Driver::read()`:

1. **Request.** The host builds a `Read` frame (`INSTR = 0x02`) for the register
   and writes it.
2. **Header.** The host reads exactly 3 bytes and verifies `0x55 0x00`; the 3rd
   byte is `LEN`.
3. **Body.** The host reads the remaining `LEN − 3` bytes.
4. **Validate.** The reassembled frame is checked for `size == LEN`, correct
   tail `0x00 0xAA`, and (when enabled) a valid checksum. The response uses
   `INSTR = Reply = 0x12`.
5. **Extract.** The host returns the payload `frame[5 .. end − 3]` — the `DATA`
   region only.

Timeouts (short/partial reads) raise `TimeoutError`; structural problems raise
`ValidationError`; a bad checksum raises `ProtocolError`. The transaction is
retried up to `DriverOptions::retry_count` times before the error propagates.

See [architecture.md](architecture.md) for the layered context and
[getting-started.md](getting-started.md) for runnable examples.
