#include "muto_link/sensor.hpp"

#include <stdexcept>
#include <vector>

namespace muto_link {

IMUAngleData Sensor::getImuAngle() {
    const auto response = read(kRegImuAngle, {0x07});
    if (response.size() != 7) {
        throw std::runtime_error("Sensor::getImuAngle response too short");
    }

    return {
        Protocol::unpackUint16BE({response[0], response[1]}),
        Protocol::unpackUint16BE({response[2], response[3]}),
        Protocol::unpackUint16BE({response[4], response[5]}),
        response[6]
    };
}

RawIMUData Sensor::getRawImuData() {
    const auto response = read(kRegImuRaw, {0x12});
    if (response.size() != 18) {
        throw std::runtime_error("Sensor::getRawImuData response too short");
    }

    return {
        Protocol::unpackUint16BE({response[0], response[1]}),
        Protocol::unpackUint16BE({response[2], response[3]}),
        Protocol::unpackUint16BE({response[4], response[5]}),
        Protocol::unpackUint16BE({response[6], response[7]}),
        Protocol::unpackUint16BE({response[8], response[9]}),
        Protocol::unpackUint16BE({response[10], response[11]}),
        Protocol::unpackUint16BE({response[12], response[13]}),
        Protocol::unpackUint16BE({response[14], response[15]}),
        Protocol::unpackUint16BE({response[16], response[17]})
    };
}

} // namespace muto_link
