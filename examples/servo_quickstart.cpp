#include <iomanip>
#include <iostream>
#include <memory>
#include <sstream>
#include <string>
#include <vector>

#include "muto_link/driver.hpp"
#include "muto_link/transport.hpp"

namespace {

std::string toHex(const std::vector<uint8_t>& bytes) {
    std::ostringstream oss;
    oss << std::hex << std::setfill('0');
    for (uint8_t b : bytes) {
        oss << std::setw(2) << static_cast<int>(b);
    }
    return oss.str();
}

} // namespace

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

        // Read servo position bytes and print as hex string (Python-like .hex())
        const auto response = driver.readServoAngle(/*servo_id=*/5);
        std::cout << "Servo position: " << toHex(response) << '\n';

        driver.close();
        return 0;
    } catch (const std::exception& e) {
        std::cerr << "Quickstart failed: " << e.what() << '\n';
        return 1;
    }
}