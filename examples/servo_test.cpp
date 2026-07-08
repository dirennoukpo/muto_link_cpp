/**
 * @file servo_test.cpp
 * @brief Example: sweep servos 1..5 to +90° one after another.
 *
 * Demonstrates the basic servo workflow: open the link, enable torque, then
 * issue movement commands with small delays so the serial bus is not flooded.
 *
 * Usage:
 * @code
 * ./muto_link_cpp_servo_test [serial_port]   # default: /dev/ttyUSB0
 * @endcode
 */

#include <iomanip>
#include <iostream>
#include <memory>
#include <string>
#include <vector>
#include <thread> // For sleeps
#include <chrono> // For timing

#include "muto_link/driver.hpp"
#include "muto_link/transport.hpp"

int main(int argc, char** argv) {
    const std::string port = (argc > 1) ? argv[1] : "/dev/ttyUSB0";

    try {
        // Set up the transport and the driver.
        auto transport = std::make_unique<muto_link::UsbSerial>(port);
        muto_link::Driver driver(std::move(transport));

        driver.open();
        std::cout << "Connection established. Enabling torque..." << std::endl;

        driver.torqueOn();
        // Small safety pause after enabling torque.
        std::this_thread::sleep_for(std::chrono::milliseconds(100));

        // Move servos 1 through 5 to +90°, one at a time.
        for (uint8_t servo_id = 1; servo_id <= 5; ++servo_id) {
            std::cout << "Moving servo " << static_cast<int>(servo_id) << " to 90°..." << std::endl;

            driver.servoMove(servo_id, 90, 1000);

            // IMPORTANT: leave a short delay between servos so the serial bus is
            // not saturated (mirrors the natural pacing of the Python client).
            std::this_thread::sleep_for(std::chrono::milliseconds(50));
        }

        // Give the motors time to finish their travel.
        std::cout << "Waiting for the movement to complete..." << std::endl;
        std::this_thread::sleep_for(std::chrono::milliseconds(1000));

        driver.close();
        std::cout << "Test completed successfully." << std::endl;
        return 0;

    } catch (const std::exception& e) {
        std::cerr << "Servo test failed: " << e.what() << "\n";
        return 1;
    }
}
