/**
 * @file servo_quickstart.cpp
 * @brief Example: the smallest useful servo program — move one servo and read
 *        its angle back in degrees.
 *
 * Usage:
 * @code
 * ./muto_link_cpp_servo_quickstart [serial_port]   # default: /dev/ttyUSB0
 * @endcode
 */

#include <iostream>
#include <memory>
#include <string>

#include "muto_link/driver.hpp"
#include "muto_link/transport.hpp"

int main(int argc, char** argv) {
    const std::string port = (argc > 1) ? argv[1] : "/dev/ttyUSB0";

    try {
        // Connect via USB serial
        auto transport = std::make_unique<muto_link::UsbSerial>(port);
        muto_link::Driver driver(std::move(transport));

        driver.open();

        // Enable servo control
        driver.torqueOn();

        // Move servo 5 to 90 degrees at speed 400
        driver.servoMove(/*servo_id=*/5, /*angle_deg=*/90, /*speed=*/400);

        // Read servo position directly in decimal degrees
        const int16_t angle_deg = driver.readServoAngleDeg(/*servo_id=*/5);
        std::cout << "Servo position (deg): " << angle_deg << '\n';

        driver.close();
        return 0;
    } catch (const std::exception& e) {
        std::cerr << "Quickstart failed: " << e.what() << '\n';
        return 1;
    }
}