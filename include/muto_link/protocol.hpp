#pragma once

#include <cstdint>
#include <vector>

namespace muto_link {

enum class Instruction : uint8_t {
    Write = 0x01,
    Read = 0x02,
    Reply = 0x12,
};

class Protocol {
public:
    static constexpr uint8_t kHeader1 = 0x55;
    static constexpr uint8_t kHeader2 = 0x00;
    static constexpr uint8_t kTail1 = 0x00;
    static constexpr uint8_t kTail2 = 0xAA;
    static constexpr std::size_t kMaxData = 250;

    static std::vector<uint8_t> buildFrame(uint8_t instruction, uint8_t address, const std::vector<uint8_t>& data);
    static uint8_t checksum(const std::vector<uint8_t>& payload);
    static bool validateFrame(const std::vector<uint8_t>& frame);

    static std::vector<uint8_t> packUint16BE(uint16_t value);
    static uint16_t unpackUint16BE(const std::vector<uint8_t>& bytes);
};

} // namespace muto_link
