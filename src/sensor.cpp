/**
 * @file sensor.cpp
 * @brief Implementation of the IMU conversions and read methods declared in
 *        sensor.hpp.
 */

#include "muto_link/sensor.hpp"

#include <stdexcept>
#include <vector>

namespace muto_link {

/**
 * @brief Convert a raw angle count (LSB) to degrees.
 *
 * Scale: 1° = 100 LSB. The raw value is interpreted as a signed 16-bit integer.
 */
float Sensor::toDegrees(uint16_t raw) {
    return static_cast<int16_t>(raw) / kAngleScale;
}

/**
 * @brief Convert a raw accelerometer count to G.
 *
 * Scale: 1 G = 8192 LSB (±4 G full-scale). The raw value is interpreted as a
 * signed 16-bit integer.
 */
float Sensor::toG(uint16_t raw) {
    return static_cast<int16_t>(raw) / kAccelScale;
}

/**
 * @brief Convert a raw accelerometer count to m/s².
 *
 * Combines the G conversion with standard gravity: a(m/s²) = a(G) × 9.80665.
 */
float Sensor::toMs2(uint16_t raw) {
    return toG(raw) * kGravityMs2;
}

/**
 * @brief Convert a raw gyroscope count to degrees per second.
 *
 * Scale: 1 °/s = 16.4 LSB (±2000 °/s full-scale). The raw value is interpreted
 * as a signed 16-bit integer.
 */
float Sensor::toDegPerSec(uint16_t raw) {
    return static_cast<int16_t>(raw) / kGyroScale;
}

/**
 * @brief Read the fused Euler angles and temperature (raw counts).
 *
 * Reads register kRegImuAngle (0x60). The reply DATA section is 7 bytes:
 * @code
 * [ROLL_H][ROLL_L][PITCH_H][PITCH_L][YAW_H][YAW_L][TEMP]
 * @endcode
 * The three angles are 16-bit big-endian; temperature is a single byte.
 */
IMUAngleData Sensor::getImuAngle() {
    // Request: read 7 data bytes (0x07).
    const auto response = read(kRegImuAngle, {0x07});

    // The reply must carry exactly the 7 expected bytes.
    if (response.size() != 7) {
        throw std::runtime_error("Sensor::getImuAngle response too short");
    }

    // Decode the angles (16-bit big-endian) and the temperature byte.
    return {
        Protocol::unpackUint16BE({response[0], response[1]}),  // Roll
        Protocol::unpackUint16BE({response[2], response[3]}),  // Pitch
        Protocol::unpackUint16BE({response[4], response[5]}),  // Yaw
        response[6]                                             // Temperature
    };
}

/**
 * @brief Read the fused Euler angles converted to degrees.
 */
EulerAnglesDeg Sensor::getImuAngleDegrees() {
    const auto raw = getImuAngle();
    return EulerAnglesDeg {
        toDegrees(raw.roll),
        toDegrees(raw.pitch),
        toDegrees(raw.yaw),
        raw.temperature,
    };
}

/**
 * @brief Read all raw 9-axis IMU data.
 *
 * Reads register kRegImuRaw (0x61). The reply DATA section is 18 bytes:
 * @code
 * [ACCEL_X_H][ACCEL_X_L][ACCEL_Y_H][ACCEL_Y_L][ACCEL_Z_H][ACCEL_Z_L]
 * [GYRO_X_H ][GYRO_X_L ][GYRO_Y_H ][GYRO_Y_L ][GYRO_Z_H ][GYRO_Z_L ]
 * [MAG_X_H  ][MAG_X_L  ][MAG_Y_H  ][MAG_Y_L  ][MAG_Z_H  ][MAG_Z_L  ]
 * @endcode
 * Every axis is a 16-bit big-endian value.
 */
RawIMUData Sensor::getRawImuData() {
    // Request: read 18 data bytes (0x12 == 18).
    const auto response = read(kRegImuRaw, {0x12});

    // The reply must carry exactly the 18 expected bytes.
    if (response.size() != 18) {
        throw std::runtime_error("Sensor::getRawImuData response too short");
    }

    // Decode all nine axes (16-bit big-endian).
    return {
        Protocol::unpackUint16BE({response[0], response[1]}),   // Accel X
        Protocol::unpackUint16BE({response[2], response[3]}),   // Accel Y
        Protocol::unpackUint16BE({response[4], response[5]}),   // Accel Z
        Protocol::unpackUint16BE({response[6], response[7]}),   // Gyro X
        Protocol::unpackUint16BE({response[8], response[9]}),   // Gyro Y
        Protocol::unpackUint16BE({response[10], response[11]}), // Gyro Z
        Protocol::unpackUint16BE({response[12], response[13]}), // Mag X
        Protocol::unpackUint16BE({response[14], response[15]}), // Mag Y
        Protocol::unpackUint16BE({response[16], response[17]})  // Mag Z
    };
}

/**
 * @brief Read the raw 9-axis data converted to physical units.
 *
 * Accelerometer in m/s², gyroscope in °/s, magnetometer as raw signed counts.
 */
Imu9AxesPhysical Sensor::getImuPhysical() {
    const auto raw = getRawImuData();
    return Imu9AxesPhysical {
        toMs2(raw.accel_x),
        toMs2(raw.accel_y),
        toMs2(raw.accel_z),
        toDegPerSec(raw.gyro_x),
        toDegPerSec(raw.gyro_y),
        toDegPerSec(raw.gyro_z),
        static_cast<float>(static_cast<int16_t>(raw.mag_x)),
        static_cast<float>(static_cast<int16_t>(raw.mag_y)),
        static_cast<float>(static_cast<int16_t>(raw.mag_z)),
    };
}

} // namespace muto_link
