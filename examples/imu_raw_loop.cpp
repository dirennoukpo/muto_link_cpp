#include <atomic>
#include <chrono>
#include <csignal>
#include <iostream>
#include <memory>
#include <string>
#include <thread>
#include <iomanip> // Pour l'affichage formaté

#include "muto_link/sensor.hpp"
#include "muto_link/transport.hpp"

namespace {
std::atomic<bool> g_running{true};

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
        
        // Configuration de l'affichage (2 décimales fixes)
        std::cout << std::fixed << std::setprecision(2);

        std::size_t sample = 0;
        while (g_running) {
            ++sample;

            const auto fusion = sensor.getImuAngle();
            const auto imu9 = sensor.getRawImuData();

            std::cout << "\n[Sample #" << sample << "]" << std::endl;

            // 1. ORIENTATION (Angles d'Euler)
            std::cout << "ORIENTATION (°) | Roll: " << std::setw(7) << muto_link::Sensor::toDegrees(fusion.roll)
                      << " | Pitch: " << std::setw(7) << muto_link::Sensor::toDegrees(fusion.pitch)
                      << " | Yaw: "   << std::setw(7) << muto_link::Sensor::toDegrees(fusion.yaw) << std::endl;

            // 2. ACCÉLÉRATION (m/s²)
            std::cout << "ACCEL (m/s²)    | X: "    << std::setw(7) << muto_link::Sensor::toMs2(imu9.accel_x)
                      << " | Y: "    << std::setw(7) << muto_link::Sensor::toMs2(imu9.accel_y)
                      << " | Z: "    << std::setw(7) << muto_link::Sensor::toMs2(imu9.accel_z) << std::endl;

            // 3. GYROSCOPE (°/s)
            std::cout << "GYRO (°/s)      | X: "    << std::setw(7) << muto_link::Sensor::toDegPerSec(imu9.gyro_x)
                      << " | Y: "    << std::setw(7) << muto_link::Sensor::toDegPerSec(imu9.gyro_y)
                      << " | Z: "    << std::setw(7) << muto_link::Sensor::toDegPerSec(imu9.gyro_z) << std::endl;

            // 4. TEMPÉRATURE
            std::cout << "TEMPÉRATURE     | " << static_cast<int>(fusion.temperature) << "°C" << std::endl;
            
            std::cout << "-------------------------------------------------------" << std::endl;
            std::cout << std::flush;

            // Fréquence de lecture (2Hz pour les tests, tu peux réduire à 20ms pour le RL)
            std::this_thread::sleep_for(std::chrono::milliseconds(500));
        }

        sensor.close();
        std::cout << "\nFin de la télémétrie." << std::endl;
        return 0;

    } catch (const std::exception& e) {
        std::cerr << "Erreur critique : " << e.what() << std::endl;
        return 1;
    }
}
