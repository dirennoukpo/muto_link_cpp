#pragma once

/**
 * @file sensor.hpp
 * @brief IMU access for the MUTO-rs: data structures, unit conversions and the
 *        Sensor class (which extends Driver).
 *
 * Sensor reuses everything Driver provides (transport, framing, retries) and
 * adds read methods for the on-board 9-axis IMU, both as raw sensor counts and
 * as ready-to-use physical units.
 *
 * @see muto_link::Sensor
 * @see muto_link::Driver
 */

#include <cstdint>

#include "muto_link/export.hpp"
#include "muto_link/driver.hpp"

namespace muto_link {

/**
 * @brief Fused 3D orientation and temperature from the IMU (raw counts).
 *
 * Holds the Euler angles (roll, pitch, yaw) produced by the MUTO-rs sensor
 * fusion, plus the sensor temperature.
 *
 * The angle fields are raw counts (1° = 100 LSB). Use Sensor::toDegrees() to
 * convert them, or call Sensor::getImuAngleDegrees() to get the angles already
 * in degrees.
 */
struct MUTO_LINK_API IMUAngleData {
    uint16_t roll;              ///< Roll angle, raw counts (LSB).
    uint16_t pitch;             ///< Pitch angle, raw counts (LSB).
    uint16_t yaw;               ///< Yaw angle, raw counts (LSB).
    uint8_t temperature;        ///< Sensor temperature in °C.
};

/**
 * @brief Raw accelerometer, gyroscope and magnetometer data (9 axes).
 *
 * Holds the nine IMU axes (3 accelerometer + 3 gyroscope + 3 magnetometer) in
 * their raw form (LSB = sensor counts). Each value should be interpreted as a
 * signed 16-bit integer.
 *
 * Convert with the Sensor helpers:
 * - accelerometer: Sensor::toMs2() (m/s²) or Sensor::toG() (G),
 * - gyroscope: Sensor::toDegPerSec() (°/s),
 * - magnetometer: no physical conversion is provided; use the raw value.
 */
struct MUTO_LINK_API RawIMUData {
    uint16_t accel_x;           ///< Accelerometer X, raw (LSB).
    uint16_t accel_y;           ///< Accelerometer Y, raw (LSB).
    uint16_t accel_z;           ///< Accelerometer Z, raw (LSB).
    uint16_t gyro_x;            ///< Gyroscope X (angular rate), raw (LSB).
    uint16_t gyro_y;            ///< Gyroscope Y (angular rate), raw (LSB).
    uint16_t gyro_z;            ///< Gyroscope Z (angular rate), raw (LSB).
    uint16_t mag_x;             ///< Magnetometer X, raw (LSB).
    uint16_t mag_y;             ///< Magnetometer Y, raw (LSB).
    uint16_t mag_z;             ///< Magnetometer Z, raw (LSB).
};

/**
 * @brief Fused Euler angles already converted to degrees.
 *
 * Returned by Sensor::getImuAngleDegrees(): the raw IMUAngleData with roll,
 * pitch and yaw expressed in degrees.
 */
struct MUTO_LINK_API EulerAnglesDeg {
    float roll;                 ///< Roll angle in degrees.
    float pitch;                ///< Pitch angle in degrees.
    float yaw;                  ///< Yaw angle in degrees.
    uint8_t temperature_c;      ///< Sensor temperature in °C.
};

/**
 * @brief 9-axis IMU data converted to physical units.
 *
 * Returned by Sensor::getImuPhysical(): accelerometer in m/s², gyroscope in
 * °/s, and magnetometer left as raw (signed) counts cast to float.
 */
struct MUTO_LINK_API Imu9AxesPhysical {
    float accel_x_ms2;          ///< Accelerometer X in m/s².
    float accel_y_ms2;          ///< Accelerometer Y in m/s².
    float accel_z_ms2;          ///< Accelerometer Z in m/s².
    float gyro_x_dps;           ///< Gyroscope X in °/s.
    float gyro_y_dps;           ///< Gyroscope Y in °/s.
    float gyro_z_dps;           ///< Gyroscope Z in °/s.
    float mag_x_raw;            ///< Magnetometer X (raw signed count as float).
    float mag_y_raw;            ///< Magnetometer Y (raw signed count as float).
    float mag_z_raw;            ///< Magnetometer Z (raw signed count as float).
};

/**
 * @brief IMU access for the MUTO-rs.
 *
 * Extends Driver with high-level methods for the on-board 9-axis IMU. Because
 * it inherits Driver's constructors (`using Driver::Driver;`), you construct a
 * Sensor exactly like a Driver — by injecting a Transport.
 *
 * It offers:
 * - fused Euler angles (roll/pitch/yaw) plus temperature,
 * - the full raw 9-axis data (accel, gyro, mag),
 * - static conversions from raw counts to physical units.
 *
 * Measurement ranges / scale factors:
 * - accelerometer: ±4 G full-scale, 1 G = 8192 LSB (::kAccelScale),
 * - gyroscope: ±2000 °/s full-scale, 1 °/s = 16.4 LSB (::kGyroScale),
 * - angles: 1° = 100 LSB (::kAngleScale).
 *
 * Example:
 * @code
 * auto transport = std::make_unique<UsbSerial>("/dev/ttyUSB0");
 * Sensor sensor(std::move(transport));
 * sensor.open();
 *
 * // Fused orientation, already in degrees:
 * EulerAnglesDeg angles = sensor.getImuAngleDegrees();
 *
 * // Raw data + manual conversion:
 * RawIMUData raw = sensor.getRawImuData();
 * float accel_x_ms2 = Sensor::toMs2(raw.accel_x);
 * float gyro_z_dps  = Sensor::toDegPerSec(raw.gyro_z);
 * @endcode
 */
class MUTO_LINK_API Sensor final : public Driver {
public:
    using Driver::Driver;

    // === Conversion constants ===

    static constexpr float kGravityMs2 = 9.80665f;     ///< Standard gravity (m/s²).
    static constexpr float kAccelScale = 8192.0f;      ///< Accelerometer scale: 1 G = 8192 LSB (±4 G full-scale).
    static constexpr float kGyroScale  = 16.4f;        ///< Gyroscope scale: 1 °/s = 16.4 LSB (±2000 °/s full-scale).
    static constexpr float kAngleScale = 100.0f;       ///< Angle scale: 1° = 100 LSB.

    // === Conversion helpers ===

    /**
     * @brief Convert a raw angle count to degrees.
     *
     * The raw value is interpreted as a signed 16-bit integer and divided by
     * ::kAngleScale.
     *
     * @param raw Raw angle count (LSB).
     * @return Angle in degrees (may be negative).
     */
    static float toDegrees(uint16_t raw);

    /**
     * @brief Convert a raw accelerometer count to G (units of 9.81 m/s²).
     *
     * Assumes a ±4 G full-scale range with 8192 LSB/G. The raw value is
     * interpreted as a signed 16-bit integer.
     *
     * @param raw Raw accelerometer count (LSB).
     * @return Acceleration in G.
     */
    static float toG(uint16_t raw);

    /**
     * @brief Convert a raw accelerometer count to m/s².
     *
     * Combines toG() with standard gravity (::kGravityMs2).
     *
     * @param raw Raw accelerometer count (LSB).
     * @return Acceleration in m/s².
     */
    static float toMs2(uint16_t raw);

    /**
     * @brief Convert a raw gyroscope count to degrees per second.
     *
     * Assumes a ±2000 °/s full-scale range with 16.4 LSB per °/s. The raw
     * value is interpreted as a signed 16-bit integer.
     *
     * @param raw Raw angular-rate count (LSB).
     * @return Angular rate in °/s.
     */
    static float toDegPerSec(uint16_t raw);

    // === Sensor read methods ===

    /**
     * @brief Read the fused Euler angles (roll, pitch, yaw) as raw counts.
     *
     * Retrieves the fused 3D orientation plus the sensor temperature.
     *
     * @return An IMUAngleData with roll/pitch/yaw as raw counts (LSB) and
     *         temperature in °C.
     *
     * @throws std::runtime_error if the read fails or the reply size is wrong.
     */
    IMUAngleData getImuAngle();

    /**
     * @brief Read the fused Euler angles already converted to degrees.
     *
     * Convenience wrapper: same data as getImuAngle(), but roll/pitch/yaw are
     * returned in degrees.
     *
     * @return An EulerAnglesDeg (degrees + temperature).
     *
     * @throws std::runtime_error if the read fails or the reply size is wrong.
     */
    EulerAnglesDeg getImuAngleDegrees();

    /**
     * @brief Read all raw 9-axis IMU data.
     *
     * Retrieves the full set: accelerometer (X, Y, Z), gyroscope (X, Y, Z) and
     * magnetometer (X, Y, Z).
     *
     * @return A RawIMUData with the nine values as raw counts (LSB).
     *
     * @throws std::runtime_error if the read fails or the reply size is wrong.
     */
    RawIMUData getRawImuData();

    /**
     * @brief Read the raw 9-axis data already converted to physical units.
     *
     * Convenience wrapper: accelerometer in m/s², gyroscope in °/s and
     * magnetometer as raw signed counts.
     *
     * @return An Imu9AxesPhysical.
     *
     * @throws std::runtime_error if the read fails or the reply size is wrong.
     */
    Imu9AxesPhysical getImuPhysical();

private:
    static constexpr uint8_t kRegImuAngle = 0x60;      ///< Register address for fused angles.
    static constexpr uint8_t kRegImuRaw   = 0x61;      ///< Register address for raw IMU data.
};

} // namespace muto_link
