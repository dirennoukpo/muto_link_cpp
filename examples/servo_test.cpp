// #include <iomanip>
// #include <iostream>
// #include <memory>
// #include <string>
// #include <vector>

// #include "muto_link/driver.hpp"
// #include "muto_link/transport.hpp"

// int main(int argc, char** argv) {
//     const std::string port = (argc > 1) ? argv[1] : "/dev/ttyUSB0";
//     const uint8_t servo_id = 5;
//     const int16_t angle_deg = 90;
//     const uint16_t speed = 400;

//     try {
//         auto transport = std::make_unique<muto_link::UsbSerial>(port);
//         muto_link::Driver driver(std::move(transport));

//         driver.open();
//         driver.torqueOn();
//         driver.servoMove(servo_id, angle_deg, speed);
//         const std::vector<uint8_t> response = driver.readServoAngle(servo_id);

//         std::cout << "Servo position: ";
//         std::cout << std::hex << std::setfill('0');
//         for (uint8_t b : response) {
//             std::cout << std::setw(2) << static_cast<int>(b);
//         }
//         std::cout << std::dec << "\n";

//         driver.close();
//         return 0;

//     } catch (const std::exception& e) {
//         std::cerr << "Servo test failed: " << e.what() << "\n";
//         return 1;
//     }
// }


#include <iomanip>
#include <iostream>
#include <memory>
#include <string>
#include <vector>
#include <thread> // Pour les pauses
#include <chrono> // Pour le temps

#include "muto_link/driver.hpp"
#include "muto_link/transport.hpp"

int main(int argc, char** argv) {
    const std::string port = (argc > 1) ? argv[1] : "/dev/ttyUSB0";

    try {
        // Initialisation du transport et du driver
        auto transport = std::make_unique<muto_link::UsbSerial>(port);
        muto_link::Driver driver(std::move(transport));

        driver.open();
        std::cout << "Connexion établie. Activation du couple..." << std::endl;
        
        driver.torqueOn();
        // Petite pause de sécurité après l'activation du torque
        std::this_thread::sleep_for(std::chrono::milliseconds(100));

        // Boucle pour bouger les servos de 1 à 5 (comme ton script Python)
        for (uint8_t servo_id = 1; servo_id <= 5; ++servo_id) {
            std::cout << "Déplacement du Servo " << static_cast<int>(servo_id) << " à 90°..." << std::endl;
            
            driver.servoMove(servo_id, 90, 1000);
            
            // TRÈS IMPORTANT : Laisser un petit délai entre chaque servo 
            // pour ne pas saturer le bus série (similaire au délai naturel de Python)
            std::this_thread::sleep_for(std::chrono::milliseconds(50));
        }

        // Laisser le temps final aux moteurs de terminer leur course
        std::cout << "Attente de la fin du mouvement..." << std::endl;
        std::this_thread::sleep_for(std::chrono::milliseconds(1000));

        driver.close();
        std::cout << "Test terminé avec succès." << std::endl;
        return 0;

    } catch (const std::exception& e) {
        std::cerr << "Servo test failed: " << e.what() << "\n";
        return 1;
    }
}
