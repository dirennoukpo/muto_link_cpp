/**
 * @file protocol.cpp
 * @brief Implementation of the MUTO wire-protocol helpers declared in
 *        protocol.hpp (frame building, checksum, validation, 16-bit packing).
 */

#include "muto_link/protocol.hpp"

#include <stdexcept>

namespace muto_link {

/**
 * @brief Build a complete, valid frame according to the MUTO protocol.
 *
 * Frame layout:
 * @code
 * [0x55][0x00] | [LEN][INSTR][ADDR][DATA...] | [CHK] | [0x00][0xAA]
 *    HEADER     |          PAYLOAD           |  CHK  |    TAIL
 * @endcode
 */
std::vector<uint8_t> Protocol::buildFrame(uint8_t instruction, uint8_t address, const std::vector<uint8_t>& data) {
    // Reject any instruction byte that is not a known Instruction value.
    if (instruction != static_cast<uint8_t>(Instruction::Write) &&
        instruction != static_cast<uint8_t>(Instruction::Read) &&
        instruction != static_cast<uint8_t>(Instruction::Reply)) {
        throw std::invalid_argument("Protocol::buildFrame unsupported instruction");
    }

    // The payload must fit the single-byte LEN field and the protocol limit.
    if (data.size() > kMaxData) {
        throw std::invalid_argument("Protocol::buildFrame data too large");
    }

    // Total frame length:
    //   LEN = data + 8
    //   (1 LEN + 1 INSTR + 1 ADDR + N DATA + 1 CHK + 2 header + 2 tail)
    const uint8_t len = static_cast<uint8_t>(data.size() + 8);

    // Assemble the payload the checksum is computed over: LEN + INSTR + ADDR + DATA.
    std::vector<uint8_t> payload;
    payload.reserve(3 + data.size());
    payload.push_back(len);
    payload.push_back(instruction);
    payload.push_back(address);
    payload.insert(payload.end(), data.begin(), data.end());

    // Checksum over the payload.
    const uint8_t chk = checksum(payload);

    // Assemble the full frame: header + payload + checksum + tail.
    std::vector<uint8_t> frame;
    frame.reserve(payload.size() + 5);
    frame.push_back(kHeader1);                       // 0x55
    frame.push_back(kHeader2);                       // 0x00
    frame.insert(frame.end(), payload.begin(), payload.end());
    frame.push_back(chk);
    frame.push_back(kTail1);                          // 0x00
    frame.push_back(kTail2);                          // 0xAA
    return frame;
}

/**
 * @brief Compute the checksum using the MUTO algorithm.
 *
 * Algorithm: `CHK = 255 - (total_sum % 256)`, summed over every payload byte.
 */
uint8_t Protocol::checksum(const std::vector<uint8_t>& payload) {
    uint16_t sum = 0;
    for (uint8_t b : payload) {
        sum += b;
    }
    return static_cast<uint8_t>(255 - (sum % 256));
}

/**
 * @brief Validate a received frame.
 *
 * Checks the header and tail bytes, the declared-vs-actual length, and the
 * checksum.
 */
bool Protocol::validateFrame(const std::vector<uint8_t>& frame) {
    // Minimum size: header(2) + LEN(1) + INSTR(1) + ADDR(1)... actually a frame
    // must be at least header + LEN + CHK + tail = 7 bytes to be well-formed.
    if (frame.size() < 7) {
        return false;
    }

    // Header bytes.
    if (frame[0] != kHeader1 || frame[1] != kHeader2) {
        return false;
    }

    // Tail bytes.
    if (frame[frame.size() - 2] != kTail1 || frame[frame.size() - 1] != kTail2) {
        return false;
    }

    // Declared length (LEN) must match the actual frame size.
    const uint8_t len = frame[2];
    if (frame.size() != static_cast<std::size_t>(len)) {
        return false;
    }

    // Recompute the checksum over the payload and compare with the received one.
    const uint8_t received_chk = frame[frame.size() - 3];
    std::vector<uint8_t> payload(frame.begin() + 2, frame.end() - 3);
    return checksum(payload) == received_chk;
}

/**
 * @brief Encode a 16-bit value in big-endian (network) byte order.
 */
std::vector<uint8_t> Protocol::packUint16BE(uint16_t value) {
    return {static_cast<uint8_t>((value >> 8) & 0xFF), static_cast<uint8_t>(value & 0xFF)};
}

/**
 * @brief Decode a 16-bit value from big-endian byte order.
 */
uint16_t Protocol::unpackUint16BE(const std::vector<uint8_t>& bytes) {
    if (bytes.size() < 2) {
        throw std::invalid_argument("Protocol::unpackUint16BE expects at least 2 bytes");
    }
    return static_cast<uint16_t>((static_cast<uint16_t>(bytes[0]) << 8) | bytes[1]);
}

} // namespace muto_link
