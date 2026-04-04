# MUTO Link C++ - Spec complete pour une librairie .so

Objectif:
- Donner a une autre IA un document unique qui resume:
  - ce qui existe deja dans le code
  - ce qui manque pour une librairie partagee (.so) complete, stable et publiable

Sources lues:
- README.md
- include/muto_link/*.hpp
- src/*.cpp
- tests/*.cpp
- CMakeLists.txt

---

## 1) Etat actuel du projet

Le projet expose deja une base fonctionnelle en C++17:
- Protocole de trame MUTO
- Driver servo haut niveau
- Extension capteurs IMU
- Transport serie POSIX (Linux/macOS)
- Tests unitaires de base (protocol, driver, sensor)

Library cible actuelle dans CMake:
- add_library(muto_link_cpp_lib ...)

Important:
- Le type de library n est pas force a SHARED.
- Donc selon le contexte CMake, la sortie peut ne pas etre un vrai .so distribue.

---

## 2) API existante (inventaire exact)

### 2.1 Namespace
- muto_link

### 2.2 Enum
- enum class Instruction : uint8_t
  - Write = 0x01
  - Read = 0x02
  - Reply = 0x12

### 2.3 Classe Protocol
Constantes:
- kHeader1 = 0x55
- kHeader2 = 0x00
- kTail1 = 0x00
- kTail2 = 0xAA
- kMaxData = 250

Methodes statiques:
- std::vector<uint8_t> buildFrame(uint8_t instruction, uint8_t address, const std::vector<uint8_t>& data)
- uint8_t checksum(const std::vector<uint8_t>& payload)
- bool validateFrame(const std::vector<uint8_t>& frame)
- std::vector<uint8_t> packUint16BE(uint16_t value)
- uint16_t unpackUint16BE(const std::vector<uint8_t>& bytes)

### 2.4 Classe abstraite Transport
Methodes virtuelles pures:
- void open()
- void close()
- std::size_t write(const std::vector<uint8_t>& data)
- std::vector<uint8_t> read(std::size_t size, double timeout_sec = 0.0)

### 2.5 Classe UsbSerial : public Transport
Constructeur:
- explicit UsbSerial(std::string port, int baud = 115200, double timeout_sec = 0.05)

Methodes:
- ~UsbSerial() override
- void open() override
- void close() override
- std::size_t write(const std::vector<uint8_t>& data) override
- std::vector<uint8_t> read(std::size_t size, double timeout_sec = 0.0) override

### 2.6 Classe Driver
Constructeur:
- explicit Driver(std::unique_ptr<Transport> transport)

Methodes:
- void open()
- void close()
- void torqueOn()
- void torqueOff()
- void servoMove(uint8_t servo_id, int16_t angle_deg, uint16_t speed)
- std::vector<uint8_t> readServoAngle(uint8_t servo_id)
- void write(uint8_t address, const std::vector<uint8_t>& data)
- std::vector<uint8_t> read(uint8_t address, const std::vector<uint8_t>& data)

### 2.7 Struct IMUAngleData
Champs:
- uint16_t roll
- uint16_t pitch
- uint16_t yaw
- uint8_t temperature

### 2.8 Struct RawIMUData
Champs:
- uint16_t accel_x
- uint16_t accel_y
- uint16_t accel_z
- uint16_t gyro_x
- uint16_t gyro_y
- uint16_t gyro_z
- uint16_t mag_x
- uint16_t mag_y
- uint16_t mag_z

### 2.9 Classe Sensor : public Driver
Constantes statiques:
- kGravityMs2 = 9.80665f
- kAccelScale = 8192.0f
- kGyroScale = 16.4f
- kAngleScale = 100.0f

Methodes statiques de conversion:
- float toDegrees(uint16_t raw)
- float toG(uint16_t raw)
- float toMs2(uint16_t raw)
- float toDegPerSec(uint16_t raw)

Methodes capteurs:
- IMUAngleData getImuAngle()
- RawIMUData getRawImuData()

---

## 3) Comportements deja verifies par tests

Protocol:
- buildFrame valide
- checksum conforme
- validateFrame detecte header/tail/checksum/len invalides
- pack/unpack uint16 big-endian

Driver:
- open/close deleguent au transport
- torqueOn/torqueOff envoient les bons registres
- servoMove encode correctement (ex 90 deg -> 0x7F)
- readServoAngle utilise le registre de lecture servo
- read/write bas niveau fonctionnels
- reject transport nullptr

Sensor:
- conversions de base valides
- getImuAngle parse 7 octets
- getRawImuData parse 18 octets
- erreur si reponse trop courte

---

## 4) Manques pour une vraie librairie .so complete

### 4.1 Packaging CMake pour SHARED + install
A ajouter dans CMake:
1. Forcer ou optionner SHARED
2. Versionning ABI (VERSION + SOVERSION)
3. Installation headers + library
4. Export CMake package (config, targets)
5. Optionnel pkg-config

Minimum attendu:
- add_library(muto_link_cpp_lib SHARED ...)
- set_target_properties(... VERSION X.Y.Z SOVERSION X)
- install(TARGETS ... EXPORT ...)
- install(DIRECTORY include/ DESTINATION include)
- install(EXPORT ... NAMESPACE muto_link:: DESTINATION lib/cmake/muto_link_cpp)
- CMakePackageConfigHelpers pour config files

### 4.2 Controle des symboles exportes
Ajouter un header export:
- include/muto_link/export.hpp

Avec macro type:
- MUTO_LINK_API

Et l appliquer sur classes publiques:
- class MUTO_LINK_API Driver
- class MUTO_LINK_API Sensor
- class MUTO_LINK_API Protocol
- class MUTO_LINK_API Transport
- class MUTO_LINK_API UsbSerial

But:
- stabilite ABI
- compatibilite Windows/Linux
- meilleure hygiene de symboles

### 4.3 API typed pour servo (au lieu de bytes bruts)
Ajouter des methodes haut niveau:
- int16_t readServoAngleDeg(uint8_t servo_id)
- uint8_t readServoStatus(uint8_t servo_id)
- void setServoOffset(uint8_t servo_id, int16_t offset_deg)

Ajouter des structures:
- struct ServoState { uint8_t id; int16_t angle_deg; uint16_t speed; bool torque_enabled; };

### 4.4 API typed pour IMU complete
Ajouter des structures converties:
- struct EulerAnglesDeg { float roll; float pitch; float yaw; uint8_t temperature_c; };
- struct Imu9AxesPhysical {
    float accel_x_ms2; float accel_y_ms2; float accel_z_ms2;
    float gyro_x_dps;  float gyro_y_dps;  float gyro_z_dps;
    float mag_x_raw;   float mag_y_raw;   float mag_z_raw;
  };

Ajouter methodes:
- EulerAnglesDeg getImuAngleDegrees()
- Imu9AxesPhysical getImuPhysical()

### 4.5 Gestion robuste des erreurs
Ajouter une hierarchie d exceptions:
- class Error : public std::runtime_error
- class TransportError : public Error
- class ProtocolError : public Error
- class TimeoutError : public TransportError
- class ValidationError : public ProtocolError

But:
- permet au client de catcher precisement

### 4.6 Timeouts et retries configurables
Ajouter config:
- struct DriverOptions { double read_timeout_sec; int retry_count; bool validate_checksum; };

Ajouter constructeur:
- explicit Driver(std::unique_ptr<Transport> transport, DriverOptions options);

### 4.7 Thread safety et sessions
Si usage multi-thread vise:
- mutex interne sur read/write (optionnel)
- doc claire: thread-safe ou non-thread-safe

### 4.8 Interface C (optionnelle mais utile IA/FFI)
Pour une .so re-utilisable par Python/Rust/Go:
- ajouter facade C dans include/muto_link/c_api.h + src/c_api.cpp

Fonctions minimales:
- muto_handle* muto_create_usb(const char* port, int baud);
- int muto_open(muto_handle*);
- int muto_close(muto_handle*);
- int muto_torque_on(muto_handle*);
- int muto_servo_move(muto_handle*, uint8_t id, int16_t angle, uint16_t speed);
- int muto_get_imu_angles(muto_handle*, muto_imu_angles* out);
- const char* muto_last_error(muto_handle*);
- void muto_destroy(muto_handle*);

### 4.9 Portabilite Windows
Actuellement transport base POSIX pur.
Pour .so cross-platform:
- ajouter backend Windows (CreateFile, ReadFile, WriteFile) ou
- migrer transport vers lib cross-platform (asio/boost::asio)

### 4.10 Qualite release
A ajouter:
- tests integration avec trames reelles
- tests timeout/retry
- tests ABI basiques
- sanitizers en CI
- versionning semantique clair

---

## 5) API cible recommandee (minimum "complete")

Conserver API actuelle + ajouter:

Nouveaux types:
- DriverOptions
- ServoState
- EulerAnglesDeg
- Imu9AxesPhysical
- Error / TransportError / ProtocolError / TimeoutError / ValidationError

Nouvelles methodes Driver:
- explicit Driver(std::unique_ptr<Transport> transport, DriverOptions options)
- int16_t readServoAngleDeg(uint8_t servo_id)
- ServoState readServoState(uint8_t servo_id)

Nouvelles methodes Sensor:
- EulerAnglesDeg getImuAngleDegrees()
- Imu9AxesPhysical getImuPhysical()

Nouveaux fichiers build/packaging:
- cmake/muto_link_cppConfig.cmake.in
- include/muto_link/export.hpp
- (optionnel) include/muto_link/c_api.h
- (optionnel) src/c_api.cpp

---

## 6) Contrat de compatibilite a donner a une autre IA

Regles a respecter:
1. Ne pas casser les signatures existantes.
2. Garder namespace muto_link.
3. Conserver comportement tests actuels.
4. Ajouter API par extension, pas par remplacement.
5. Produire un vrai binaire partage avec ABI versionnee.
6. Fournir installation consommable via find_package.

Definition de done (.so complete):
- Build: libmuto_link_cpp_lib.so generee
- Install: headers + .so + CMake package installes
- Utilisation externe: projet tiers peut faire find_package puis lier muto_link::muto_link_cpp_lib
- Tests unitaires passent
- Exemple client externe compile et s execute

---

## 7) Plan de travail conseille pour l autre IA

Phase 1:
- Ajouter export symbols
- Passer la cible en SHARED + VERSION/SOVERSION
- Ajouter install + export package CMake

Phase 2:
- Ajouter DriverOptions et exceptions typées
- Ajouter API typed servo/imu
- Ajouter tests associes

Phase 3:
- Ajouter C API optionnelle
- Ajouter CI release (linux) + package

Phase 4:
- Portabilite Windows
- Stabilisation ABI + docs finales

---

## 8) Notes de coherence actuelles

- README decrit une librairie deja riche; le code correspond globalement a cette description.
- Le coeur fonctionnel est present.
- Le principal manque pour une vraie distribution .so est le packaging ABI/install/export CMake et quelques API typed pour eviter les bytes bruts cote utilisateur.

Fin du document.
