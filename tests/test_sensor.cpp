#include <cassert>
#include <cstdint>
#include <cmath>
#include <memory>

#include "muto_link/sensor.hpp"

#include "test_support.hpp"

using muto_link::Instruction;
using muto_link::Protocol;
using muto_link::Sensor;

static void test_conversion_helpers() {
    assert(Sensor::toDegrees(0x0064) == 1.0f);
    assert(Sensor::toDegrees(0xFF9C) == -1.0f);

    assert(Sensor::toG(0x2000) == 1.0f);
    assert(Sensor::toG(0xE000) == -1.0f);

    const float ms2 = Sensor::toMs2(0x2000);
    assert(std::fabs(ms2 - Sensor::kGravityMs2) < 1e-4f);

    assert(Sensor::toDegPerSec(0x0010) == (16.0f / Sensor::kGyroScale));
    assert(Sensor::toDegPerSec(0xFFF0) == (-16.0f / Sensor::kGyroScale));
}

static void test_get_imu_angle() {
    auto transport = std::make_unique<test_support::FakeTransport>();
    auto* raw = transport.get();
    raw->next_read = Protocol::buildFrame(
        static_cast<uint8_t>(Instruction::Reply),
        0x60,
        {0x00, 0x5A, 0x01, 0x2C, 0x02, 0x58, 0x25}
    );
    Sensor sensor(std::move(transport));

    sensor.open();
    const auto imu = sensor.getImuAngle();

    const auto expected_request = Protocol::buildFrame(
        static_cast<uint8_t>(Instruction::Read),
        0x60,
        {0x07}
    );
    assert(raw->last_write == expected_request);
    assert(imu.roll == 0x005A);
    assert(imu.pitch == 0x012C);
    assert(imu.yaw == 0x0258);
    assert(imu.temperature == 0x25);
}

static void test_get_raw_imu_data() {
    auto transport = std::make_unique<test_support::FakeTransport>();
    auto* raw = transport.get();
    raw->next_read = Protocol::buildFrame(
        static_cast<uint8_t>(Instruction::Reply),
        0x61,
        {
            0x00, 0x01,
            0x00, 0x02,
            0x00, 0x03,
            0x00, 0x04,
            0x00, 0x05,
            0x00, 0x06,
            0x00, 0x07,
            0x00, 0x08,
            0x00, 0x09
        }
    );
    Sensor sensor(std::move(transport));

    sensor.open();
    const auto imu = sensor.getRawImuData();

    const auto expected_request = Protocol::buildFrame(
        static_cast<uint8_t>(Instruction::Read),
        0x61,
        {0x12}
    );
    assert(raw->last_write == expected_request);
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

static void test_sensor_short_response() {
    auto transport = std::make_unique<test_support::FakeTransport>();
    auto* raw = transport.get();
    raw->next_read = {0x55, 0x00, 0x08};
    Sensor sensor(std::move(transport));

    sensor.open();

    bool thrown = false;
    try {
        (void)sensor.getImuAngle();
    } catch (const std::runtime_error&) {
        thrown = true;
    }
    assert(thrown);
}

int main() {
    test_conversion_helpers();
    test_get_imu_angle();
    test_get_raw_imu_data();
    test_sensor_short_response();
    return 0;
}