#include <cassert>
#include <cstdint>
#include <stdexcept>
#include <vector>

#include "muto_link/protocol.hpp"

using muto_link::Instruction;
using muto_link::Protocol;

static void test_build_frame_success() {
    const std::vector<uint8_t> data = {0x01, 0x02, 0x03};
    const auto frame = Protocol::buildFrame(static_cast<uint8_t>(Instruction::Write), 0x2B, data);

    assert(frame.size() == data.size() + 8);
    assert(frame[0] == Protocol::kHeader1);
    assert(frame[1] == Protocol::kHeader2);
    assert(frame[2] == static_cast<uint8_t>(data.size() + 8));
    assert(frame[3] == static_cast<uint8_t>(Instruction::Write));
    assert(frame[4] == 0x2B);
    assert(frame[frame.size() - 2] == Protocol::kTail1);
    assert(frame[frame.size() - 1] == Protocol::kTail2);
    assert(Protocol::validateFrame(frame));
}

static void test_build_frame_invalid_instruction() {
    bool thrown = false;
    try {
        (void)Protocol::buildFrame(0x99, 0x2B, {});
    } catch (const std::invalid_argument&) {
        thrown = true;
    }
    assert(thrown);
}

static void test_build_frame_size_limit() {
    std::vector<uint8_t> data(Protocol::kMaxData + 1, 0xAA);

    bool thrown = false;
    try {
        (void)Protocol::buildFrame(static_cast<uint8_t>(Instruction::Write), 0x2B, data);
    } catch (const std::invalid_argument&) {
        thrown = true;
    }
    assert(thrown);
}

static void test_validate_frame_failures() {
    const auto frame = Protocol::buildFrame(static_cast<uint8_t>(Instruction::Write), 0x2B, {0x01});

    auto bad_header = frame;
    bad_header[0] = 0x54;
    assert(!Protocol::validateFrame(bad_header));

    auto bad_tail = frame;
    bad_tail[bad_tail.size() - 1] = 0xAB;
    assert(!Protocol::validateFrame(bad_tail));

    auto bad_checksum = frame;
    bad_checksum[bad_checksum.size() - 3] ^= 0x01;
    assert(!Protocol::validateFrame(bad_checksum));

    auto bad_length = frame;
    bad_length[2] = static_cast<uint8_t>(bad_length[2] + 1);
    assert(!Protocol::validateFrame(bad_length));
}

static void test_pack_unpack_uint16() {
    const auto packed = Protocol::packUint16BE(0x1234);
    assert(packed.size() == 2);
    assert(packed[0] == 0x12);
    assert(packed[1] == 0x34);
    assert(Protocol::unpackUint16BE(packed) == 0x1234);

    bool thrown = false;
    try {
        (void)Protocol::unpackUint16BE({0x12});
    } catch (const std::invalid_argument&) {
        thrown = true;
    }
    assert(thrown);
}

static void test_checksum_matches_manual_calculation() {
    const std::vector<uint8_t> payload = {0x08, 0x01, 0x26, 0x00};
    const auto chk = Protocol::checksum(payload);

    uint16_t sum = 0;
    for (uint8_t byte : payload) {
        sum += byte;
    }
    const auto expected = static_cast<uint8_t>(255 - (sum % 256));
    assert(chk == expected);
}

int main() {
    test_build_frame_success();
    test_build_frame_invalid_instruction();
    test_build_frame_size_limit();
    test_validate_frame_failures();
    test_pack_unpack_uint16();
    test_checksum_matches_manual_calculation();
    return 0;
}