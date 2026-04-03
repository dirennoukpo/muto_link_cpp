#include "muto_link/protocol.hpp"

#include <stdexcept>

namespace muto_link {

std::vector<uint8_t> Protocol::buildFrame(uint8_t instruction, uint8_t address, const std::vector<uint8_t>& data) {
    if (instruction != static_cast<uint8_t>(Instruction::Write) &&
        instruction != static_cast<uint8_t>(Instruction::Read) &&
        instruction != static_cast<uint8_t>(Instruction::Reply)) {
        throw std::invalid_argument("Protocol::buildFrame unsupported instruction");
    }

    if (data.size() > kMaxData) {
        throw std::invalid_argument("Protocol::buildFrame data too large");
    }

    const uint8_t len = static_cast<uint8_t>(data.size() + 8); // Full frame length
    std::vector<uint8_t> payload;
    payload.reserve(3 + data.size());
    payload.push_back(len);
    payload.push_back(instruction);
    payload.push_back(address);
    payload.insert(payload.end(), data.begin(), data.end());

    const uint8_t chk = checksum(payload);

    std::vector<uint8_t> frame;
    frame.reserve(payload.size() + 5);
    frame.push_back(kHeader1);
    frame.push_back(kHeader2);
    frame.insert(frame.end(), payload.begin(), payload.end());
    frame.push_back(chk);
    frame.push_back(kTail1);
    frame.push_back(kTail2);
    return frame;
}

uint8_t Protocol::checksum(const std::vector<uint8_t>& payload) {
    uint16_t sum = 0;
    for (uint8_t b : payload) {
        sum += b;
    }
    return static_cast<uint8_t>(255 - (sum % 256));
}

bool Protocol::validateFrame(const std::vector<uint8_t>& frame) {
    if (frame.size() < 7) {
        return false;
    }
    if (frame[0] != kHeader1 || frame[1] != kHeader2) {
        return false;
    }
    if (frame[frame.size() - 2] != kTail1 || frame[frame.size() - 1] != kTail2) {
        return false;
    }

    const uint8_t len = frame[2];
    if (frame.size() != static_cast<std::size_t>(len)) {
        return false;
    }

    const uint8_t received_chk = frame[frame.size() - 3];
    std::vector<uint8_t> payload(frame.begin() + 2, frame.end() - 3);
    return checksum(payload) == received_chk;
}

std::vector<uint8_t> Protocol::packUint16BE(uint16_t value) {
    return {static_cast<uint8_t>((value >> 8) & 0xFF), static_cast<uint8_t>(value & 0xFF)};
}

uint16_t Protocol::unpackUint16BE(const std::vector<uint8_t>& bytes) {
    if (bytes.size() < 2) {
        throw std::invalid_argument("Protocol::unpackUint16BE expects at least 2 bytes");
    }
    return static_cast<uint16_t>((static_cast<uint16_t>(bytes[0]) << 8) | bytes[1]);
}

} // namespace muto_link
