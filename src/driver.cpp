#include "muto_link/driver.hpp"

#include <stdexcept>

namespace muto_link {

Driver::Driver(std::unique_ptr<Transport> transport) : transport_(std::move(transport)) {
    if (!transport_) {
        throw std::invalid_argument("Driver requires a non-null transport");
    }
}

void Driver::open() {
    transport_->open();
}

void Driver::close() {
    transport_->close();
}

void Driver::torqueOn() {
    const auto frame = Protocol::buildFrame(
        static_cast<uint8_t>(Instruction::Write), kRegTorque, {0x00});
    transport_->write(frame);
}

void Driver::torqueOff() {
    const auto frame = Protocol::buildFrame(
        static_cast<uint8_t>(Instruction::Write), kRegTorqueOff, {0x00});
    transport_->write(frame);
}

void Driver::servoMove(uint8_t servo_id, int16_t angle_deg, uint16_t speed) {
    if (servo_id < 1 || servo_id > 18) {
        throw std::invalid_argument("Driver::servoMove servo_id must be between 1 and 18");
    }

    // Match Python mapping: user angle [-90, 90] -> protocol signed byte [-128, 127]
    int16_t clamped_angle = angle_deg;
    if (clamped_angle < -90) {
        clamped_angle = -90;
    } else if (clamped_angle > 90) {
        clamped_angle = 90;
    }

    int16_t protocol_angle = 0;
    if (clamped_angle < 0) {
        protocol_angle = static_cast<int16_t>((clamped_angle * 128 + (clamped_angle > 0 ? 45 : -45)) / 90);
    } else {
        protocol_angle = static_cast<int16_t>((clamped_angle * 127 + 45) / 90);
    }

    const uint8_t angle_byte = static_cast<uint8_t>(protocol_angle & 0xFF);

    std::vector<uint8_t> data;
    data.push_back(servo_id);
    const auto speed_bytes = Protocol::packUint16BE(speed);
    data.push_back(angle_byte);
    data.insert(data.end(), speed_bytes.begin(), speed_bytes.end());

    const auto frame = Protocol::buildFrame(
        static_cast<uint8_t>(Instruction::Write), kRegServoPosition, data);
    transport_->write(frame);
}

std::vector<uint8_t> Driver::readServoAngle(uint8_t servo_id) {
    if (servo_id < 1 || servo_id > 18) {
        throw std::invalid_argument("Driver::readServoAngle servo_id must be between 1 and 18");
    }
    return read(kRegServoAngleRead, {servo_id});
}

void Driver::write(uint8_t address, const std::vector<uint8_t>& data) {
    const auto frame = Protocol::buildFrame(static_cast<uint8_t>(Instruction::Write), address, data);
    transport_->write(frame);
}

std::vector<uint8_t> Driver::read(uint8_t address, const std::vector<uint8_t>& data) {
    const auto frame = Protocol::buildFrame(static_cast<uint8_t>(Instruction::Read), address, data);
    transport_->write(frame);

    const auto header = transport_->read(3, 1.0);
    if (header.size() != 3) {
        throw std::runtime_error("Driver::read failed to read response header");
    }
    if (header[0] != Protocol::kHeader1 || header[1] != Protocol::kHeader2) {
        throw std::runtime_error("Driver::read invalid response header");
    }

    const uint8_t frame_len = header[2];
    if (frame_len < 5) {
        throw std::runtime_error("Driver::read invalid frame length");
    }

    const auto remaining = transport_->read(static_cast<std::size_t>(frame_len) - 3, 1.0);
    if (remaining.size() < static_cast<std::size_t>(frame_len) - 3) {
        throw std::runtime_error("Driver::read incomplete response frame");
    }

    std::vector<uint8_t> full_frame;
    full_frame.reserve(header.size() + remaining.size());
    full_frame.insert(full_frame.end(), header.begin(), header.end());
    full_frame.insert(full_frame.end(), remaining.begin(), remaining.end());

    if (full_frame.size() != frame_len) {
        throw std::runtime_error("Driver::read response size does not match LEN");
    }

    if (full_frame[full_frame.size() - 2] != Protocol::kTail1 ||
        full_frame[full_frame.size() - 1] != Protocol::kTail2) {
        throw std::runtime_error("Driver::read invalid response tail");
    }

    return std::vector<uint8_t>(full_frame.begin() + 5, full_frame.end() - 3);
}

} // namespace muto_link
