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

static void test_open_close_passthrough() {
    auto transport = std::make_unique<test_support::FakeTransport>();
    auto* raw = transport.get();
    Driver driver(std::move(transport));

    driver.open();
    assert(raw->opened);

    driver.close();
    assert(!raw->opened);
}

static void test_torque_commands() {
    auto transport = std::make_unique<test_support::FakeTransport>();
    auto* raw = transport.get();
    Driver driver(std::move(transport));

    driver.open();
    driver.torqueOn();

    const auto expected_on = Protocol::buildFrame(
        static_cast<uint8_t>(Instruction::Write),
        0x26,
        {0x00}
    );
    assert(raw->last_write == expected_on);

    driver.torqueOff();
    const auto expected_off = Protocol::buildFrame(
        static_cast<uint8_t>(Instruction::Write),
        0x27,
        {0x00}
    );
    assert(raw->last_write == expected_off);
}

static void test_servo_move_frame_encoding() {
    auto transport = std::make_unique<test_support::FakeTransport>();
    auto* raw = transport.get();
    Driver driver(std::move(transport));

    driver.open();
    driver.servoMove(5, 90, 1000);

    const auto expected = Protocol::buildFrame(
        static_cast<uint8_t>(Instruction::Write),
        0x40,
        {
            5,
            0x7F,
            0x03, 0xE8,
        }
    );
    assert(raw->last_write == expected);
}

static void test_servo_move_validation() {
    auto transport = std::make_unique<test_support::FakeTransport>();
    Driver driver(std::move(transport));

    bool thrown = false;
    try {
        driver.servoMove(0, 90, 1000);
    } catch (const std::invalid_argument&) {
        thrown = true;
    }
    assert(thrown);
}

static void test_read_servo_angle() {
    auto transport = std::make_unique<test_support::FakeTransport>();
    auto* raw = transport.get();
    raw->next_read = Protocol::buildFrame(
        static_cast<uint8_t>(Instruction::Reply),
        0x50,
        {0x12, 0x34}
    );
    Driver driver(std::move(transport));

    driver.open();
    const auto response = driver.readServoAngle(7);

    const auto expected = Protocol::buildFrame(
        static_cast<uint8_t>(Instruction::Read),
        0x50,
        {7}
    );
    assert(raw->last_write == expected);
    assert(response == std::vector<uint8_t>({0x12, 0x34}));
}

static void test_low_level_access() {
    auto transport = std::make_unique<test_support::FakeTransport>();
    auto* raw = transport.get();
    Driver driver(std::move(transport));

    driver.open();
    driver.write(0x50, {0xAA, 0xBB});
    assert(!raw->last_write.empty());

    raw->next_read = Protocol::buildFrame(
        static_cast<uint8_t>(Instruction::Reply),
        0x51,
        {0x77}
    );
    const auto response = driver.read(0x51, {0x01});
    assert(response == std::vector<uint8_t>({0x77}));
}

static void test_null_transport_rejected() {
    bool thrown = false;
    try {
        Driver driver(nullptr);
        (void)driver;
    } catch (const std::invalid_argument&) {
        thrown = true;
    }
    assert(thrown);
}

int main() {
    test_open_close_passthrough();
    test_torque_commands();
    test_servo_move_frame_encoding();
    test_servo_move_validation();
    test_read_servo_angle();
    test_low_level_access();
    test_null_transport_rejected();
    return 0;
}