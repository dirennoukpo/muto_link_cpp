/**
 * @file test_sensor.cpp
 * @brief Unit tests for the Sensor class.
 *
 * These tests use plain <cassert> assertions (no external test framework)
 * and cover the whole sensor surface:
 * - IMU data conversion helpers (degrees, G, m/s², °/s)
 * - Reading the fused Euler angles
 * - Reading the raw 9-axis IMU data
 * - Automatic conversion to physical units
 * - Handling of malformed responses
 */

#include <cassert>
#include <cstdint>
#include <cmath>
#include <memory>

#include "muto_link/sensor.hpp"

#include "test_support.hpp"

using muto_link::Instruction;
using muto_link::Protocol;
using muto_link::Sensor;

/**
 * @brief Tests the IMU data conversion helpers.
 *
 * Verifies that the conversion helpers produce the expected values:
 * - toDegrees(): LSB to degrees (factor 100)
 * - toG(): LSB to G units (factor 8192)
 * - toMs2(): LSB to m/s² (combines toG() and gravity)
 * - toDegPerSec(): LSB to °/s (factor 16.4)
 */
static void test_conversion_helpers() {
    // Angle conversion
    assert(Sensor::toDegrees(0x0064) == 1.0f);    // 100 LSB = 1°
    assert(Sensor::toDegrees(0xFF9C) == -1.0f);   // -100 LSB = -1°

    // Acceleration conversion
    assert(Sensor::toG(0x2000) == 1.0f);         // 8192 LSB = 1G
    assert(Sensor::toG(0xE000) == -1.0f);        // -8192 LSB = -1G

    // m/s² conversion (1G = 9.80665 m/s²)
    const float ms2 = Sensor::toMs2(0x2000);
    assert(std::fabs(ms2 - Sensor::kGravityMs2) < 1e-4f);

    // Angular velocity conversion
    assert(Sensor::toDegPerSec(0x0010) == (16.0f / Sensor::kGyroScale));
    assert(Sensor::toDegPerSec(0xFFF0) == (-16.0f / Sensor::kGyroScale));
}

/**
 * @brief Tests reading the raw Euler angles.
 *
 * Verifies that getImuAngle():
 * - Sends the correct read command (register 0x60, 7 bytes)
 * - Correctly decodes the 3 angles (big-endian) and the temperature
 */
static void test_get_imu_angle() {
    auto transport = std::make_unique<test_support::FakeTransport>();
    auto* raw = transport.get();

    // Simulated response: roll=0x005A, pitch=0x012C, yaw=0x0258, temp=0x25
    raw->next_read = Protocol::buildFrame(
        static_cast<uint8_t>(Instruction::Reply),
        0x60,  // IMU angles register
        {0x00, 0x5A, 0x01, 0x2C, 0x02, 0x58, 0x25}
    );
    Sensor sensor(std::move(transport));

    sensor.open();
    const auto imu = sensor.getImuAngle();

    // Check the command that was sent
    const auto expected_request = Protocol::buildFrame(
        static_cast<uint8_t>(Instruction::Read),
        0x60,
        {0x07}  // Request 7 bytes
    );
    assert(raw->last_write == expected_request);

    // Check the decoded values
    assert(imu.roll == 0x005A);
    assert(imu.pitch == 0x012C);
    assert(imu.yaw == 0x0258);
    assert(imu.temperature == 0x25);
}

/**
 * @brief Tests reading the Euler angles in degrees.
 *
 * Verifies that getImuAngleDegrees() automatically converts the raw values
 * to degrees and the temperature to °C.
 */
static void test_get_imu_angle_degrees() {
    auto transport = std::make_unique<test_support::FakeTransport>();
    auto* raw = transport.get();

    // Simulated response: roll=1°, pitch=-1°, yaw=0°, temp=26°C
    raw->next_read = Protocol::buildFrame(
        static_cast<uint8_t>(Instruction::Reply),
        0x60,
        {0x00, 0x64, 0xFF, 0x9C, 0x00, 0x00, 0x1A}
    );
    Sensor sensor(std::move(transport));

    sensor.open();
    const auto angles = sensor.getImuAngleDegrees();

    // Check the conversions
    assert(angles.roll == 1.0f);
    assert(angles.pitch == -1.0f);
    assert(angles.yaw == 0.0f);
    assert(angles.temperature_c == 0x1A);
}

/**
 * @brief Tests reading the raw 9-axis IMU data.
 *
 * Verifies that getRawImuData():
 * - Sends the correct command (register 0x61, 18 bytes)
 * - Correctly decodes the 9 axes as big-endian 16-bit values
 */
static void test_get_raw_imu_data() {
    auto transport = std::make_unique<test_support::FakeTransport>();
    auto* raw = transport.get();

    // Simulated response with 9 test values (1 through 9)
    raw->next_read = Protocol::buildFrame(
        static_cast<uint8_t>(Instruction::Reply),
        0x61,  // Raw IMU data register
        {
            0x00, 0x01,  // accel_x = 1
            0x00, 0x02,  // accel_y = 2
            0x00, 0x03,  // accel_z = 3
            0x00, 0x04,  // gyro_x = 4
            0x00, 0x05,  // gyro_y = 5
            0x00, 0x06,  // gyro_z = 6
            0x00, 0x07,  // mag_x = 7
            0x00, 0x08,  // mag_y = 8
            0x00, 0x09   // mag_z = 9
        }
    );
    Sensor sensor(std::move(transport));

    sensor.open();
    const auto imu = sensor.getRawImuData();

    // Check the command that was sent
    const auto expected_request = Protocol::buildFrame(
        static_cast<uint8_t>(Instruction::Read),
        0x61,
        {0x12}  // Request 18 bytes (0x12 = 18)
    );
    assert(raw->last_write == expected_request);

    // Check every decoded value
    assert(imu.accel_x == 1);
    assert(imu.accel_y == 2);
    assert(imu.accel_z == 3);
    assert(imu.gyro_x == 4);
    assert(imu.gyro_y == 5);
    assert(imu.gyro_z == 6);
    assert(imu.mag_x == 7);
    assert(imu.mag_y == 8);
    assert(imu.mag_z == 9);
}

/**
 * @brief Tests reading the IMU data in physical units.
 *
 * Verifies that getImuPhysical() automatically converts every raw value into
 * physical units (m/s², °/s, etc.).
 */
static void test_get_imu_physical() {
    auto transport = std::make_unique<test_support::FakeTransport>();
    auto* raw = transport.get();

    // Simulated response with known test values
    raw->next_read = Protocol::buildFrame(
        static_cast<uint8_t>(Instruction::Reply),
        0x61,
        {
            0x20, 0x00,  // accel_x = +1G
            0xE0, 0x00,  // accel_y = -1G
            0x00, 0x00,  // accel_z = 0
            0x00, 0x10,  // gyro_x = +16 LSB
            0xFF, 0xF0,  // gyro_y = -16 LSB
            0x00, 0x00,  // gyro_z = 0
            0x00, 0x01,  // mag_x = +1
            0xFF, 0xFF,  // mag_y = -1
            0x00, 0x02   // mag_z = +2
        }
    );
    Sensor sensor(std::move(transport));

    sensor.open();
    const auto imu = sensor.getImuPhysical();

    // Check the physical conversions
    assert(std::fabs(imu.accel_x_ms2 - Sensor::kGravityMs2) < 1e-4f);  // +1G
    assert(std::fabs(imu.accel_y_ms2 + Sensor::kGravityMs2) < 1e-4f);  // -1G
    assert(imu.gyro_x_dps == (16.0f / Sensor::kGyroScale));           // +16 LSB
    assert(imu.gyro_y_dps == (-16.0f / Sensor::kGyroScale));          // -16 LSB
    assert(imu.mag_x_raw == 1.0f);                                    // +1 (no conversion)
    assert(imu.mag_y_raw == -1.0f);                                   // -1 (no conversion)
    assert(imu.mag_z_raw == 2.0f);                                    // +2 (no conversion)
}

/**
 * @brief Tests handling of responses that are too short.
 *
 * Verifies that the read methods reject responses that do not contain enough
 * data.
 */
static void test_sensor_short_response() {
    auto transport = std::make_unique<test_support::FakeTransport>();
    auto* raw = transport.get();

    // Simulate a response that is too short (only a partial header)
    raw->next_read = {0x55, 0x00, 0x08};
    Sensor sensor(std::move(transport));

    sensor.open();

    bool thrown = false;
    try {
        (void)sensor.getImuAngle();  // Should fail on an incomplete response
    } catch (const std::runtime_error&) {
        thrown = true;
    }
    assert(thrown);
}

/**
 * @brief Test entry point.
 *
 * Runs every Sensor unit test in sequence.
 */
int main() {
    test_conversion_helpers();
    test_get_imu_angle();
    test_get_imu_angle_degrees();
    test_get_raw_imu_data();
    test_get_imu_physical();
    test_sensor_short_response();
    return 0;
}