/**
 * @file test_protocol.cpp
 * @brief Unit tests for the Protocol class.
 *
 * These tests use plain <cassert> assertions (no external test framework)
 * and cover the whole protocol surface:
 * - Building valid frames
 * - Validating received frames
 * - Computing and verifying checksums
 * - Encoding/decoding 16-bit integers
 * - Error handling and size limits
 */

#include <cassert>
#include <cstdint>
#include <stdexcept>
#include <vector>

#include "muto_link/protocol.hpp"

using muto_link::Instruction;
using muto_link::Protocol;

/**
 * @brief Tests successful construction of a frame.
 *
 * Verifies that buildFrame() produces a correctly structured frame with
 * header, length, instruction, address, data, checksum and tail.
 */
static void test_build_frame_success() {
    const std::vector<uint8_t> data = {0x01, 0x02, 0x03};
    const auto frame = Protocol::buildFrame(static_cast<uint8_t>(Instruction::Write), 0x2B, data);

    // Check the total size (8 framing bytes + payload data)
    assert(frame.size() == data.size() + 8);

    // Check the header bytes
    assert(frame[0] == Protocol::kHeader1);
    assert(frame[1] == Protocol::kHeader2);

    // Check the total length field
    assert(frame[2] == static_cast<uint8_t>(data.size() + 8));

    // Check the instruction and address
    assert(frame[3] == static_cast<uint8_t>(Instruction::Write));
    assert(frame[4] == 0x2B);

    // Check the tail bytes
    assert(frame[frame.size() - 2] == Protocol::kTail1);
    assert(frame[frame.size() - 1] == Protocol::kTail2);

    // Check that the frame validates itself
    assert(Protocol::validateFrame(frame));
}

/**
 * @brief Tests rejection of invalid instructions.
 *
 * Verifies that buildFrame() rejects unrecognized instruction codes.
 */
static void test_build_frame_invalid_instruction() {
    bool thrown = false;
    try {
        (void)Protocol::buildFrame(0x99, 0x2B, {});  // Invalid instruction
    } catch (const std::invalid_argument&) {
        thrown = true;
    }
    assert(thrown);
}

/**
 * @brief Tests the payload size limit.
 *
 * Verifies that buildFrame() rejects payloads that are too large
 * (exceeding kMaxData = 250 bytes).
 */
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

/**
 * @brief Tests frame validation failure cases.
 *
 * Verifies that validateFrame() correctly detects:
 * - Corrupted header bytes
 * - Corrupted tail bytes
 * - Invalid checksums
 * - Incorrect length fields
 */
static void test_validate_frame_failures() {
    const auto frame = Protocol::buildFrame(static_cast<uint8_t>(Instruction::Write), 0x2B, {0x01});

    // Corrupted header
    auto bad_header = frame;
    bad_header[0] = 0x54;  // Wrong header1
    assert(!Protocol::validateFrame(bad_header));

    // Corrupted tail
    auto bad_tail = frame;
    bad_tail[bad_tail.size() - 1] = 0xAB;  // Wrong tail byte
    assert(!Protocol::validateFrame(bad_tail));

    // Corrupted checksum
    auto bad_checksum = frame;
    bad_checksum[bad_checksum.size() - 3] ^= 0x01;  // Flip one bit of the checksum
    assert(!Protocol::validateFrame(bad_checksum));

    // Incorrect length field
    auto bad_length = frame;
    bad_length[2] = static_cast<uint8_t>(bad_length[2] + 1);  // Wrong length
    assert(!Protocol::validateFrame(bad_length));
}

/**
 * @brief Tests encoding and decoding of 16-bit integers.
 *
 * Verifies that packUint16BE() and unpackUint16BE() are inverses of each
 * other and that unpackUint16BE() validates the size of its input.
 */
static void test_pack_unpack_uint16() {
    // Normal encode/decode round-trip
    const auto packed = Protocol::packUint16BE(0x1234);
    assert(packed.size() == 2);
    assert(packed[0] == 0x12);  // MSB
    assert(packed[1] == 0x34);  // LSB
    assert(Protocol::unpackUint16BE(packed) == 0x1234);

    // Reject input that is too short
    bool thrown = false;
    try {
        (void)Protocol::unpackUint16BE({0x12});  // Only a single byte
    } catch (const std::invalid_argument&) {
        thrown = true;
    }
    assert(thrown);
}

/**
 * @brief Tests the checksum computation.
 *
 * Verifies that checksum() produces the same result as a manual computation
 * following the algorithm: 255 - (sum % 256).
 */
static void test_checksum_matches_manual_calculation() {
    const std::vector<uint8_t> payload = {0x08, 0x01, 0x26, 0x00};
    const auto chk = Protocol::checksum(payload);

    // Reference computation done by hand
    uint16_t sum = 0;
    for (uint8_t byte : payload) {
        sum += byte;
    }
    const auto expected = static_cast<uint8_t>(255 - (sum % 256));
    assert(chk == expected);
}

/**
 * @brief Test entry point.
 *
 * Runs every protocol unit test in sequence.
 */
int main() {
    test_build_frame_success();
    test_build_frame_invalid_instruction();
    test_build_frame_size_limit();
    test_validate_frame_failures();
    test_pack_unpack_uint16();
    test_checksum_matches_manual_calculation();
    return 0;
}