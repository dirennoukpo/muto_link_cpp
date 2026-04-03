// #include <atomic>
// #include <chrono>
// #include <csignal>
// #include <iostream>
// #include <memory>
// #include <string>
// #include <thread>

// #include "muto_link/sensor.hpp"
// #include "muto_link/transport.hpp"

// namespace {
// std::atomic<bool> g_running{true};

// void handleSigInt(int) {
//     g_running = false;
// }

// int16_t toSigned(uint16_t v) {
//     return static_cast<int16_t>(v);
// }
// } // namespace

// int main(int argc, char** argv) {
//     const std::string port = (argc > 1) ? argv[1] : "/dev/ttyUSB0";

//     std::signal(SIGINT, handleSigInt);

//     try {
//         auto transport = std::make_unique<muto_link::UsbSerial>(port);
//         muto_link::Sensor sensor(std::move(transport));

//         sensor.open();
//         std::cout << "IMU raw loop started on " << port << " (Ctrl+C to stop)\n";

//         std::size_t sample = 0;
//         while (g_running) {
//             ++sample;

//             const auto fusion = sensor.getImuAngle();
//             const auto imu9 = sensor.getRawImuData();

//             std::cout << "sample=" << sample << "\n";
//             std::cout << "fusion_decimal: "
//                       << "roll=" << fusion.roll << ", "
//                       << "pitch=" << fusion.pitch << ", "
//                       << "yaw=" << fusion.yaw << ", "
//                       << "temp=" << static_cast<int>(fusion.temperature) << "\n";

//             std::cout << "accel_decimal: "
//                       << "x=" << imu9.accel_x << ", "
//                       << "y=" << imu9.accel_y << ", "
//                       << "z=" << imu9.accel_z << "\n";
//             std::cout << "gyro_decimal: "
//                       << "x=" << imu9.gyro_x << ", "
//                       << "y=" << imu9.gyro_y << ", "
//                       << "z=" << imu9.gyro_z << "\n";
//             std::cout << "mag_decimal: "
//                       << "x=" << imu9.mag_x << ", "
//                       << "y=" << imu9.mag_y << ", "
//                       << "z=" << imu9.mag_z << "\n";

//             std::cout << "accel_signed_i16: "
//                       << "x=" << toSigned(imu9.accel_x) << ", "
//                       << "y=" << toSigned(imu9.accel_y) << ", "
//                       << "z=" << toSigned(imu9.accel_z) << "\n";
//             std::cout << "gyro_signed_i16: "
//                       << "x=" << toSigned(imu9.gyro_x) << ", "
//                       << "y=" << toSigned(imu9.gyro_y) << ", "
//                       << "z=" << toSigned(imu9.gyro_z) << "\n";
//             std::cout << "mag_signed_i16: "
//                       << "x=" << toSigned(imu9.mag_x) << ", "
//                       << "y=" << toSigned(imu9.mag_y) << ", "
//                       << "z=" << toSigned(imu9.mag_z) << "\n";
//             std::cout << "----\n";
//             std::cout << std::flush;

//             std::this_thread::sleep_for(std::chrono::milliseconds(500));
//         }

//         sensor.close();
//         std::cout << "IMU raw loop stopped\n";
//         return 0;
//     } catch (const std::exception& e) {
//         std::cerr << "IMU raw loop failed: " << e.what() << "\n";
//         return 1;
//     }
// }




// #include <atomic>
// #include <chrono>
// #include <csignal>
// #include <iostream>
// #include <memory>
// #include <string>
// #include <thread>
// #include <iomanip> // Pour l'affichage des décimales

// #include "muto_link/sensor.hpp"
// #include "muto_link/transport.hpp"

// namespace {
// std::atomic<bool> g_running{true};

// void handleSigInt(int) {
//     g_running = false;
// }

// // Convertit l'angle brut en degrés réels (Facteur 100)
// float toDegrees(uint16_t raw) {
//     return static_cast<int16_t>(raw) / 100.0f;
// }

// // Convertit l'accélération brute en G (Gravité)
// // Basé sur ta valeur Z=8362, on divise par ~8192 (échelle standard 4G)
// float toG(uint16_t raw) {
//     return static_cast<int16_t>(raw) / 8192.0f;
// }

// // Convertit le gyroscope en degrés/seconde
// float toDegPerSec(uint16_t raw) {
//     return static_cast<int16_t>(raw) / 16.4f; // Échelle standard 2000dps
// }

// } // namespace

// int main(int argc, char** argv) {
//     const std::string port = (argc > 1) ? argv[1] : "/dev/ttyUSB0";
//     std::signal(SIGINT, handleSigInt);

//     try {
//         auto transport = std::make_unique<muto_link::UsbSerial>(port);
//         muto_link::Sensor sensor(std::move(transport));

//         sensor.open();
//         std::cout << "--- IMU CLEAN DATA STARTED (Ctrl+C to stop) ---\n";
        
//         // Fixe l'affichage à 2 chiffres après la virgule
//         std::cout << std::fixed << std::setprecision(2);

//         std::size_t sample = 0;
//         while (g_running) {
//             ++sample;
//             const auto fusion = sensor.getImuAngle();
//             const auto imu9 = sensor.getRawImuData();

//             std::cout << "\n[Sample #" << sample << "]\n";
            
//             // 1. Angles de fusion (Orientation du robot)
//             std::cout << "ORIENTATION (°) | Roll: " << std::setw(6) << toDegrees(fusion.roll)
//                       << " | Pitch: " << std::setw(6) << toDegrees(fusion.pitch)
//                       << " | Yaw: " << std::setw(6) << toDegrees(fusion.yaw) << "\n";

//             // 2. Accéléromètre (Force G)
//             std::cout << "ACCEL (G)       | X: " << std::setw(6) << toG(imu9.accel_x)
//                       << " | Y: " << std::setw(6) << toG(imu9.accel_y)
//                       << " | Z: " << std::setw(6) << toG(imu9.accel_z) << "\n";

//             // 3. Gyroscope (Vitesse de rotation)
//             std::cout << "GYRO (°/s)     | X: " << std::setw(6) << toDegPerSec(imu9.gyro_x)
//                       << " | Y: " << std::setw(6) << toDegPerSec(imu9.gyro_y)
//                       << " | Z: " << std::setw(6) << toDegPerSec(imu9.gyro_z) << "\n";

//             // 4. Température
//             std::cout << "TEMPÉRATURE     | " << static_cast<int>(fusion.temperature) << "°C\n";
//             std::cout << "-------------------------------------------------------\n";
            
//             std::cout << std::flush;
//             std::this_thread::sleep_for(std::chrono::milliseconds(500));
//         }

//         sensor.close();
//         std::cout << "\nLoop stopped.\n";
//         return 0;
//     } catch (const std::exception& e) {
//         std::cerr << "Error: " << e.what() << "\n";
//         return 1;
//     }
// }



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

// Constantes physiques
constexpr float GRAVITY_MS2 = 9.80665f;
constexpr float ACCEL_SCALE = 8192.0f; // 1G = 8192 LSB (pour l'échelle 4G)
constexpr float GYRO_SCALE  = 16.4f;   // 1°/s = 16.4 LSB (pour 2000dps)
constexpr float ANGLE_SCALE = 100.0f;  // 1° = 100 LSB

void handleSigInt(int) {
    g_running = false;
}

// --- FONCTIONS DE CONVERSION ---

// Convertit en Degrés (Fusion Roll/Pitch/Yaw)
float toDegrees(uint16_t raw) {
    return static_cast<int16_t>(raw) / ANGLE_SCALE;
}

// Convertit en G (Accélération relative)
float toG(uint16_t raw) {
    return static_cast<int16_t>(raw) / ACCEL_SCALE;
}

// Convertit en m/s² (Accélération absolue)
float toMs2(uint16_t raw) {
    return toG(raw) * GRAVITY_MS2;
}

// Convertit en °/s (Vitesse de rotation)
float toDegPerSec(uint16_t raw) {
    return static_cast<int16_t>(raw) / GYRO_SCALE;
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
            std::cout << "ORIENTATION (°) | Roll: " << std::setw(7) << toDegrees(fusion.roll)
                      << " | Pitch: " << std::setw(7) << toDegrees(fusion.pitch)
                      << " | Yaw: "   << std::setw(7) << toDegrees(fusion.yaw) << std::endl;

            // 2. ACCÉLÉRATION (m/s²)
            std::cout << "ACCEL (m/s²)    | X: "    << std::setw(7) << toMs2(imu9.accel_x)
                      << " | Y: "    << std::setw(7) << toMs2(imu9.accel_y)
                      << " | Z: "    << std::setw(7) << toMs2(imu9.accel_z) << std::endl;

            // 3. GYROSCOPE (°/s)
            std::cout << "GYRO (°/s)      | X: "    << std::setw(7) << toDegPerSec(imu9.gyro_x)
                      << " | Y: "    << std::setw(7) << toDegPerSec(imu9.gyro_y)
                      << " | Z: "    << std::setw(7) << toDegPerSec(imu9.gyro_z) << std::endl;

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
