/**
 * @file test_driver.cpp
 * @brief Unit tests for the Driver class.
 *
 * These tests use plain <cassert> assertions (no external test framework)
 * and rely on FakeTransport to emulate communication without real hardware.
 * They cover:
 * - Opening/closing the transport
 * - Torque enable/disable commands
 * - Encoding of servo commands
 * - Parameter validation
 * - Read operations
 * - Low-level register access
 */

#include <cassert>
#include <cstdint>
#include <memory>
#include <stdexcept>
#include <vector>

#include "muto_link/driver.hpp"

#include "test_support.hpp"

using muto_link::Driver;
using muto_link::Instruction;
using muto_link::Protocol;

/**
 * @brief Tests that opening/closing the driver propagates to the transport.
 *
 * Verifies that Driver::open() calls Transport::open() and
 * Driver::close() calls Transport::close().
 */
static void test_open_close_passthrough() {
    auto transport = std::make_unique<test_support::FakeTransport>();
    auto* raw = transport.get();
    Driver driver(std::move(transport));

    driver.open();
    assert(raw->opened);

    driver.close();
    assert(!raw->opened);
}

/**
 * @brief Tests the torque enable/disable commands.
 *
 * Verifies that torqueOn() and torqueOff() send the correct frames to the
 * correct registers (0x26 for ON, 0x27 for OFF).
 */
static void test_torque_commands() {
    auto transport = std::make_unique<test_support::FakeTransport>();
    auto* raw = transport.get();
    Driver driver(std::move(transport));

    driver.open();
    driver.torqueOn();

    // Check the torque-enable frame
    const auto expected_on = Protocol::buildFrame(
        static_cast<uint8_t>(Instruction::Write),
        0x26,  // Torque ON register
        {0x00}
    );
    assert(raw->last_write == expected_on);

    driver.torqueOff();

    // Check the torque-disable frame
    const auto expected_off = Protocol::buildFrame(
        static_cast<uint8_t>(Instruction::Write),
        0x27,  // Torque OFF register
        {0x00}
    );
    assert(raw->last_write == expected_off);
}

/**
 * @brief Tests the encoding of servo move commands.
 *
 * Verifies that servoMove() correctly encodes:
 * - The servo ID
 * - The converted angle (90° -> 0x7F)
 * - The speed (1000 -> 0x03E8 in big-endian)
 */
static void test_servo_move_frame_encoding() {
    auto transport = std::make_unique<test_support::FakeTransport>();
    auto* raw = transport.get();
    Driver driver(std::move(transport));

    driver.open();
    driver.servoMove(5, 90, 1000);

    // Expected frame: Write to 0x40 with [servo_id, angle_byte, speed_high, speed_low]
    const auto expected = Protocol::buildFrame(
        static_cast<uint8_t>(Instruction::Write),
        0x40,  // Servo position register
        {
            5,       // Servo ID
            0x7F,    // Angle 90° converted
            0x03, 0xE8,  // Speed 1000 in big-endian
        }
    );
    assert(raw->last_write == expected);
}

/**
 * @brief Tests parameter validation in servoMove().
 *
 * Verifies that servoMove() rejects invalid servo IDs
 * (must be between 1 and 18).
 */
static void test_servo_move_validation() {
    auto transport = std::make_unique<test_support::FakeTransport>();
    Driver driver(std::move(transport));

    bool thrown = false;
    try {
        driver.servoMove(0, 90, 1000);  // ID 0 is invalid
    } catch (const std::invalid_argument&) {
        thrown = true;
    }
    assert(thrown);
}

/**
 * @brief Tests reading a servo's raw angle data.
 *
 * Simulates a board response and verifies that readServoAngle() returns the
 * correct data after decoding the frame.
 */
static void test_read_servo_angle() {
    auto transport = std::make_unique<test_support::FakeTransport>();
    auto* raw = transport.get();

    // Simulate the board response: a Reply frame carrying all 18 servo angles
    // (one signed byte per servo, so servo 7 lives at index 6).
    raw->next_read = Protocol::buildFrame(
        static_cast<uint8_t>(Instruction::Reply),
        0x50,  // Servo angle register
        {
            0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
            0x5A,
            0x00, 0x00, 0x00, 0x00, 0x00,
            0x00, 0x00, 0x00, 0x00, 0x00, 0x00
        }
    );
    Driver driver(std::move(transport));

    driver.open();
    const auto response = driver.readServoAngle(7);

    // Check that the read command was sent
    const auto expected = Protocol::buildFrame(
        static_cast<uint8_t>(Instruction::Read),
        0x50,
        {7}  // ID of the servo to read
    );
    assert(raw->last_write == expected);

    // Check that the response data is correct
    assert(response.size() == 18);
    assert(response[6] == 0x5A);
}

/**
 * @brief Tests reading a servo's angle in degrees.
 *
 * Exercises readServoAngleDeg(), which extracts the target servo's byte from
 * the 18-byte response and converts it to degrees.
 */
static void test_read_servo_angle_deg() {
    auto transport = std::make_unique<test_support::FakeTransport>();
    auto* raw = transport.get();

    // Simulate an 18-servo response where servo 3 reads +90° (0x7F)
    raw->next_read = Protocol::buildFrame(
        static_cast<uint8_t>(Instruction::Reply),
        0x50,
        {
            0x00, 0x00, 0x7F,
            0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
            0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
            0x00, 0x00, 0x00
        }
    );
    Driver driver(std::move(transport));

    driver.open();
    const auto angle = driver.readServoAngleDeg(3);
    assert(angle == 90);
}

/**
 * @brief Tests conversion of a negative angle.
 *
 * Verifies that a negative protocol byte is correctly converted to degrees.
 */
static void test_read_servo_angle_deg_negative() {
    auto transport = std::make_unique<test_support::FakeTransport>();
    auto* raw = transport.get();

    // Servo 5 = -90° in protocol units => 0x80 (i.e. -128 as a signed byte)
    raw->next_read = Protocol::buildFrame(
        static_cast<uint8_t>(Instruction::Reply),
        0x50,
        {
            0x00, 0x00, 0x00, 0x00, 0x80,
            0x00, 0x00, 0x00, 0x00, 0x00,
            0x00, 0x00, 0x00, 0x00, 0x00,
            0x00, 0x00, 0x00
        }
    );
    Driver driver(std::move(transport));

    driver.open();
    const auto angle = driver.readServoAngleDeg(5);
    assert(angle == -90);
}

/**
 * @brief Tests reading a servo's full state.
 *
 * Exercises readServoState(), which returns a complete structure with the
 * servo's ID, angle, speed and torque state.
 */
static void test_read_servo_state() {
    auto transport = std::make_unique<test_support::FakeTransport>();
    auto* raw = transport.get();

    // Simulate an 18-servo response where servo 2 reads ~45° (0x40)
    raw->next_read = Protocol::buildFrame(
        static_cast<uint8_t>(Instruction::Reply),
        0x50,
        {
            0x00, 0x40,
            0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
            0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
            0x00, 0x00, 0x00, 0x00
        }
    );
    Driver driver(std::move(transport));

    driver.open();
    const auto state = driver.readServoState(2);

    // Check every field of the returned state
    assert(state.id == 2);
    assert(state.angle_deg == 45);
    assert(state.speed == 0);
    assert(state.torque_enabled);
}

/**
 * @brief Tests low-level register access.
 *
 * Verifies that the write() and read() methods work correctly for direct
 * register access.
 */
static void test_low_level_access() {
    auto transport = std::make_unique<test_support::FakeTransport>();
    auto* raw = transport.get();
    Driver driver(std::move(transport));

    driver.open();

    // Write path
    driver.write(0x50, {0xAA, 0xBB});
    assert(!raw->last_write.empty());

    // Read path with a simulated response
    raw->next_read = Protocol::buildFrame(
        static_cast<uint8_t>(Instruction::Reply),
        0x51,
        {0x77}
    );
    const auto response = driver.read(0x51, {0x01});
    assert(response == std::vector<uint8_t>({0x77}));
}

/**
 * @brief Tests that the constructor rejects a null transport.
 *
 * Verifies that Driver(nullptr) throws std::invalid_argument.
 */
static void test_null_transport_rejected() {
    bool thrown = false;
    try {
        Driver driver(nullptr);
        (void)driver;  // Avoid unused-variable warning
    } catch (const std::invalid_argument&) {
        thrown = true;
    }
    assert(thrown);
}

/**
 * @brief Test entry point.
 *
 * Runs every unit test in sequence. If an assertion fails, the program
 * aborts with a non-zero exit status.
 */
int main() {
    test_open_close_passthrough();
    test_torque_commands();
    test_servo_move_frame_encoding();
    test_servo_move_validation();
    test_read_servo_angle();
    test_read_servo_angle_deg();
    test_read_servo_angle_deg_negative();
    test_read_servo_state();
    test_low_level_access();
    test_null_transport_rejected();
    return 0;
}