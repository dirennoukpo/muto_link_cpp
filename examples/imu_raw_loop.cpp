/**
 * @file imu_raw_loop.cpp
 * @brief Example: continuously print IMU telemetry using the C++ API.
 *
 * Opens a Sensor, then loops reading the fused Euler angles and the raw 9-axis
 * data, printing them in physical units until Ctrl+C is pressed.
 *
 * Usage:
 * @code
 * ./muto_link_cpp_imu_raw_loop [serial_port]   # default: /dev/ttyUSB0
 * @endcode
 */

#include <atomic>
#include <chrono>
#include <csignal>
#include <iostream>
#include <memory>
#include <string>
#include <thread>
#include <iomanip> // For formatted output

#include "muto_link/sensor.hpp"
#include "muto_link/transport.hpp"

namespace {
std::atomic<bool> g_running{true};

// Ctrl+C handler: request a clean shutdown of the read loop.
void handleSigInt(int) {
    g_running = false;
}

} // namespace

int main(int argc, char** argv) {
    const std::string port = (argc > 1) ? argv[1] : "/dev/ttyUSB0";

    std::signal(SIGINT, handleSigInt);

    try {
        auto transport = std::make_unique<muto_link::UsbSerial>(port);
        muto_link::Sensor sensor(std::move(transport));

        sensor.open();
        std::cout << "--- MUTO RS : IMU TELEMETRY STARTED ---" << std::endl;
        std::cout << "Port: " << port << " | Ctrl+C to stop" << std::endl;

        // Fixed-point output with 2 decimals.
        std::cout << std::fixed << std::setprecision(2);

        std::size_t sample = 0;
        while (g_running) {
            ++sample;

            const auto fusion = sensor.getImuAngle();
            const auto imu9 = sensor.getRawImuData();

            std::cout << "\n[Sample #" << sample << "]" << std::endl;

            // 1. ORIENTATION (Euler angles)
            std::cout << "ORIENTATION (°) | Roll: " << std::setw(7) << muto_link::Sensor::toDegrees(fusion.roll)
                      << " | Pitch: " << std::setw(7) << muto_link::Sensor::toDegrees(fusion.pitch)
                      << " | Yaw: "   << std::setw(7) << muto_link::Sensor::toDegrees(fusion.yaw) << std::endl;

            // 2. ACCELERATION (m/s²)
            std::cout << "ACCEL (m/s²)    | X: "    << std::setw(7) << muto_link::Sensor::toMs2(imu9.accel_x)
                      << " | Y: "    << std::setw(7) << muto_link::Sensor::toMs2(imu9.accel_y)
                      << " | Z: "    << std::setw(7) << muto_link::Sensor::toMs2(imu9.accel_z) << std::endl;

            // 3. GYROSCOPE (°/s)
            std::cout << "GYRO (°/s)      | X: "    << std::setw(7) << muto_link::Sensor::toDegPerSec(imu9.gyro_x)
                      << " | Y: "    << std::setw(7) << muto_link::Sensor::toDegPerSec(imu9.gyro_y)
                      << " | Z: "    << std::setw(7) << muto_link::Sensor::toDegPerSec(imu9.gyro_z) << std::endl;

            // 4. TEMPERATURE
            std::cout << "TEMPERATURE     | " << static_cast<int>(fusion.temperature) << "°C" << std::endl;

            std::cout << "-------------------------------------------------------" << std::endl;
            std::cout << std::flush;

            // Sampling rate (2 Hz here; reduce the delay for tighter loops).
            std::this_thread::sleep_for(std::chrono::milliseconds(500));
        }

        sensor.close();
        std::cout << "\nTelemetry stopped." << std::endl;
        return 0;

    } catch (const std::exception& e) {
        std::cerr << "Critical error: " << e.what() << std::endl;
        return 1;
    }
}
