#pragma once

#include <cstdint>

#include "muto_link/driver.hpp"

namespace muto_link {

struct IMUAngleData {
    uint16_t roll;
    uint16_t pitch;
    uint16_t yaw;
    uint8_t temperature;
};

struct RawIMUData {
    uint16_t accel_x;
    uint16_t accel_y;
    uint16_t accel_z;
    uint16_t gyro_x;
    uint16_t gyro_y;
    uint16_t gyro_z;
    uint16_t mag_x;
    uint16_t mag_y;
    uint16_t mag_z;
};

class Sensor final : public Driver {
public:
    using Driver::Driver;

    IMUAngleData getImuAngle();
    RawIMUData getRawImuData();

private:
    static constexpr uint8_t kRegImuAngle = 0x60;
    static constexpr uint8_t kRegImuRaw = 0x61;
};

} // namespace muto_link
