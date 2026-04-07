# MUTO Link C++

Bibliothèque C++ pour la communication et le contrôle du robot **MUTO-rs** via liaison série. Cette bibliothèque offre une interface haut-niveau complète pour :

- 🎮 **Contrôle des servomoteurs** : activation/désactivation du couple, positionnement précis avec contrôle de vitesse
- 📊 **Gestion de l'IMU** : lecture des angles d'Euler (Roll/Pitch/Yaw) et des données brutes 9-axes (accélération, gyroscope, magnétomètre)
- 🔌 **Communication série** : gestion transparente du port USB/UART avec protocole propriétaire

## Table des matières

- [Caractéristiques](#caractéristiques)
- [Architecture](#architecture)
- [Installation](#installation)
- [Utilisation rapide](#utilisation-rapide)
- [Exemples détaillés](#exemples-détaillés)
- [Documentation API](#documentation-api)
- [Build et tests](#build-et-tests)

## Caractéristiques

### Pour les servomoteurs
- ✅ Activation/désactivation du couple sur tous les servos
- ✅ Déplacement vers un angle cible (-90° à +90°) avec contrôle de vitesse
- ✅ Lecture de la position actuelle d'un servo
- ✅ Accès bas-niveau aux registres pour cas avancés
- ✅ Support de 18 servos numérotés 1-18

### Pour l'IMU
- ✅ Lecture des angles d'Euler (Roll, Pitch, Yaw) fusionnés
- ✅ Lecture des données brutes complètes 9-axes
- ✅ Facteurs d'échelle pré-configurés pour conversions immédates
- ✅ Accélération en m/s² ou G
- ✅ Vitesse angulaire en °/s
- ✅ Température intégrée

### Infrastructure
- ✅ Couche de transport modulable et testable
- ✅ Protocole robuste avec checksum et validation de trames
- ✅ Gestion automatique des ressources (RAII)
- ✅ Excellente gestion d'erreurs
- ✅ C++17 compliant

## Architecture

La bibliothèque est organisée en 4 couches :

```
┌─────────────────────────────────────┐
│  Application (Sensor / Driver)      │  Haut niveau : servos et IMU
├─────────────────────────────────────┤
│  Driver                             │  Ordonnancer de commandes
├─────────────────────────────────────┤
│  Protocol                           │  Construction/validation de trames
├─────────────────────────────────────┤
│  Transport (UsbSerial)              │  Communication série brute
└─────────────────────────────────────┘
```

### Composants principaux

#### `Transport`
Interface abstraite pour la communication série. Implémentée par `UsbSerial` qui gère :
- Ouverture/fermeture du port
- Configuration de la liaison (débit, bits, parité)
- Lecture/écriture non-bloquante avec timeout
- Utilisation d'API POSIX standards

#### `Protocol`
Gestion du protocole MUTO avec format de trame :
```
[0x55][0x00] [LEN] [INSTR] [ADDR] [DATA...] [CHK] [0x00][0xAA]
   EN-TÊTE          <- PAYLOAD ->         CHK        QUEUE
```
Offre : construction de trames, calcul de checksum, validation.

#### `Driver`
Pilote haut-niveau pour servomoteurs. Fournit :
- `open()` / `close()` : gestion de la connexion
- `torqueOn()` / `torqueOff()` : contrôle du couple
- `servoMove(id, angle, speed)` : déplacement de servo
- `readServoAngle(id)` : lecture d'angle
- `read()` / `write()` : accès bas-niveau

#### `Sensor`
Extension du `Driver` pour l'IMU. Ajoute :
- `getImuAngle()` : angles d'Euler + température
- `getRawImuData()` : données 9-axes brutes
- Fonctions de conversion : `toDegrees()`, `toMs2()`, `toDegPerSec()`

## Installation

### Pré-requis
- CMake >= 3.16
- Compilateur C++17 (g++, clang, MSVC ≥ 2017)
- Linux/macOS/Windows

### Build

```bash
# Cloner le repositoire
git clone <url_du_repo>
cd muto_link_cpp

# Créer un répertoire build
mkdir build && cd build

# Configurer et compiler
cmake ..
cmake --build .

# Tests (optionnel)
ctest

# Installation (optionnel)
cmake --install .
```

### Options CMake
```bash
cmake -DMUTO_LINK_CPP_BUILD_TESTS=ON -DMUTO_LINK_CPP_BUILD_EXAMPLES=ON ..
```

## Utilisation rapide

### Contrôle des servomoteurs

```cpp
#include <memory>
#include "muto_link/driver.hpp"
#include "muto_link/transport.hpp"

int main() {
    try {
        // Initialisation du transport et du driver
        auto transport = std::make_unique<muto_link::UsbSerial>("/dev/ttyUSB0", 115200);
        muto_link::Driver driver(std::move(transport));

        // Connexion à la carte MUTO
        driver.open();

        // Activation du couple sur tous les servos
        driver.torqueOn();

        // Déplacement du servo 5 à 90° avec vitesse 1000
        driver.servoMove(5, 90, 1000);

        // Lecture de l'angle actuel (valeur parsee en degres)
        auto angle_deg = driver.readServoAngleDeg(5);
        std::cout << "Servo 5 angle: " << angle_deg << "°" << std::endl;

        // Fermeture
        driver.close();
        return 0;

    } catch (const std::exception& e) {
        std::cerr << "Erreur : " << e.what() << std::endl;
        return 1;
    }
}
```

### Lecture de l'IMU

```cpp
#include <memory>
#include "muto_link/sensor.hpp"
#include "muto_link/transport.hpp"

int main() {
    try {
        auto transport = std::make_unique<muto_link::UsbSerial>("/dev/ttyUSB0");
        muto_link::Sensor sensor(std::move(transport));

        sensor.open();

        // Lire les angles d'Euler
        auto angles = sensor.getImuAngle();
        float roll_deg = muto_link::Sensor::toDegrees(angles.roll);
        float pitch_deg = muto_link::Sensor::toDegrees(angles.pitch);
        float yaw_deg = muto_link::Sensor::toDegrees(angles.yaw);
        int temp = static_cast<int>(angles.temperature);

        std::cout << "Roll: " << roll_deg << "°, Pitch: " << pitch_deg 
                  << "°, Yaw: " << yaw_deg << "°, Temp: " << temp << "°C" << std::endl;

        // Lire les données brutes 9-axes
        auto raw = sensor.getRawImuData();
        float accel_x = muto_link::Sensor::toMs2(raw.accel_x);
        float gyro_z = muto_link::Sensor::toDegPerSec(raw.gyro_z);

        std::cout << "Accel X: " << accel_x << " m/s², Gyro Z: " << gyro_z << " °/s" << std::endl;

        sensor.close();
        return 0;

    } catch (const std::exception& e) {
        std::cerr << "Erreur : " << e.what() << std::endl;
        return 1;
    }
}
```

## Exemples détaillés

### Boucle de contrôle servos

```cpp
#include <chrono>
#include <thread>
#include "muto_link/driver.hpp"
#include "muto_link/transport.hpp"

void servo_control_loop() {
    auto transport = std::make_unique<muto_link::UsbSerial>("/dev/ttyUSB0");
    muto_link::Driver driver(std::move(transport));
    
    driver.open();
    driver.torqueOn();
    
    // Boucle 1 : déplacer les servos 1-5 de -90° à +90°
    for (int angle = -90; angle <= 90; angle += 10) {
        for (uint8_t servo_id = 1; servo_id <= 5; ++servo_id) {
            driver.servoMove(servo_id, angle, 1000);
            std::this_thread::sleep_for(std::chrono::milliseconds(50));
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(200));
    }
    
    driver.close();
}
```

### Télémétrie IMU continue

```cpp
#include <atomic>
#include <csignal>
#include <iostream>
#include <iomanip>
#include "muto_link/sensor.hpp"
#include "muto_link/transport.hpp"

std::atomic<bool> g_running{true};

void signal_handler(int) {
    g_running = false;
}

void telemetry_loop() {
    std::signal(SIGINT, signal_handler);
    
    auto transport = std::make_unique<muto_link::UsbSerial>("/dev/ttyUSB0");
    muto_link::Sensor sensor(std::move(transport));
    
    sensor.open();
    std::cout << std::fixed << std::setprecision(2);
    
    while (g_running) {
        auto angles = sensor.getImuAngle();
        auto raw = sensor.getRawImuData();
        
        std::cout << "\rRoll: " << std::setw(7) << muto_link::Sensor::toDegrees(angles.roll)
                  << "° | Accel X: " << std::setw(7) << muto_link::Sensor::toMs2(raw.accel_x)
                  << " m/s² | Gyro Z: " << std::setw(7) << muto_link::Sensor::toDegPerSec(raw.gyro_z)
                  << " °/s" << std::flush;
        
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }
    
    sensor.close();
    std::cout << "\nFin de la télémétrie" << std::endl;
}
```

## Documentation API

### Transport
- `Transport::open()` : ouvre la connexion
- `Transport::close()` : ferme la connexion
- `Transport::write(data)` : envoie des octets
- `Transport::read(size, timeout)` : reçoit des octets

### Protocol
- `Protocol::buildFrame(instr, addr, data)` : crée une trame
- `Protocol::checksum(payload)` : calcule le checksum
- `Protocol::validateFrame(frame)` : valide une trame reçue
- `Protocol::packUint16BE(value)` : encode en big-endian
- `Protocol::unpackUint16BE(bytes)` : décode depuis big-endian

### Driver
- `Driver::open()` / `Driver::close()` : gestion connexion
- `Driver::torqueOn()` / `Driver::torqueOff()` : contrôle couple
- `Driver::servoMove(id, angle, speed)` : déplacement servo
- `Driver::readServoAngle(id)` : lecture d'angle
- `Driver::write(addr, data)` / `Driver::read(addr, data)` : accès bas-niveau

### Sensor
- `Sensor::getImuAngle()` : angles d'Euler + température
- `Sensor::getRawImuData()` : données brutes 9-axes
- `Sensor::toDegrees(raw)` : conversion angle (°)
- `Sensor::toMs2(raw)` : conversion accélération (m/s²)
- `Sensor::toDegPerSec(raw)` : conversion vitesse angulaire (°/s)

## Build et tests

### Compiler les exemples

```bash
cd build
cmake --build . --target muto_link_cpp_servo_test
./examples/muto_link_cpp_servo_test /dev/ttyUSB0

cmake --build . --target muto_link_cpp_imu_raw_loop
./examples/muto_link_cpp_imu_raw_loop /dev/ttyUSB0
```

### Lancer les tests

```bash
cd build
ctest --verbose

# Ou individuellement
./test_protocol
./test_driver
./test_sensor
```

### Exemple charge dynamiquement la librairie

```bash
cmake --build build --target muto_link_cpp_imu_raw_loop_loader
./build/muto_link_cpp_imu_raw_loop_loader ./build/libmuto_link_cpp_lib.so /dev/ttyUSB0
```

### Exemple Python via ctypes

```bash
python3 examples/imu_raw_loop_py.py ./build/libmuto_link_cpp_lib.so /dev/ttyUSB0
```

## Utilisation en librairie partagée

Le projet produit maintenant une librairie partagee installable avec support de `find_package`.

### Construction et installation

```bash
cmake -S . -B build -DMUTO_LINK_CPP_BUILD_SHARED=ON -DMUTO_LINK_CPP_BUILD_TESTS=ON
cmake --build build
cmake --install build --prefix /tmp/muto_install
```

### Utilisation depuis un projet tiers

```cmake
cmake_minimum_required(VERSION 3.16)
project(client_app LANGUAGES CXX)

find_package(muto_link_cpp REQUIRED)

add_executable(client main.cpp)
target_link_libraries(client PRIVATE muto_link::muto_link_cpp_lib)
```

### C API

Une facade C est exposee pour faciliter l'usage via FFI (Python, Rust, Go, ctypes, etc.).

Exemple minimal:

```c
#include "muto_link/c_api.h"

int main(void) {
    muto_handle* handle = muto_create_usb("/dev/ttyUSB0", 115200);
    if (!handle) {
        return 1;
    }

    if (muto_open(handle) != 0) {
        muto_destroy(handle);
        return 1;
    }

    muto_imu_angles angles;
    if (muto_get_imu_angles(handle, &angles) == 0) {
        (void)angles;
    }

    muto_close(handle);
    muto_destroy(handle);
    return 0;
}
```

## Notes importantes

### Débits supportés
- 9600, 19200, 38400, 57600, **115200** (par défaut), 230400, 460800

### Plages d'angles servo
- **Utilisateur** : -90° à +90°
- **Protocole** : -128 à +127 (auto-conversion)

### Facteurs d'échelle IMU
- **Accélération** : 1G = 8192 LSB (±4G full-scale)
- **Gyroscope** : 1°/s = 16.4 LSB (±2000°/s full-scale)
- **Angles** : 1° = 100 LSB

### Gestion d'erreurs
Toutes les opérations peuvent lever `std::runtime_error` ou `std::invalid_argument`. Encapsulez-les dans des try/catch.

### Support plateforme
- ✅ Linux (testé)
- ✅ macOS (supposé fonctionne)
- ⚠️ Windows (API POSIX manquante, adaptation nécessaire)

## Licence

À définir

## Auteur

TEKBOT Robotics, Bénin

## Contribuer

Les contributions sont bienvenues ! N'hésitez pas à soumettre des issues ou des pull requests.