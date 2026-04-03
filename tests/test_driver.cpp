/**
 * @file test_driver.cpp
 * @brief Tests unitaires pour la classe Driver.
 *
 * Ce fichier contient tous les tests unitaires de la classe Driver.
 * Les tests utilisent FakeTransport pour simuler la communication
 * sans matériel réel et vérifient :
 * - L'ouverture/fermeture du transport
 * - Les commandes de couple (torque)
 * - L'encodage des commandes servo
 * - La validation des paramètres
 * - Les opérations de lecture
 * - L'accès bas-niveau aux registres
 */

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

/**
 * @brief Test que l'ouverture/fermeture du driver se propage au transport.
 *
 * Vérifie que Driver::open() appelle Transport::open() et
 * Driver::close() appelle Transport::close().
 */
static void test_open_close_passthrough() {
    auto transport = std::make_unique<test_support::FakeTransport>();
    auto* raw = transport.get();
    Driver driver(std::move(transport));

    driver.open();
    assert(raw->opened);

    driver.close();
    assert(!raw->opened);
}

/**
 * @brief Test des commandes d'activation/désactivation du couple.
 *
 * Vérifie que torqueOn() et torqueOff() envoient les bonnes trames
 * aux registres corrects (0x26 pour ON, 0x27 pour OFF).
 */
static void test_torque_commands() {
    auto transport = std::make_unique<test_support::FakeTransport>();
    auto* raw = transport.get();
    Driver driver(std::move(transport));

    driver.open();
    driver.torqueOn();

    // Vérifier la trame d'activation du couple
    const auto expected_on = Protocol::buildFrame(
        static_cast<uint8_t>(Instruction::Write),
        0x26,  // Registre torque ON
        {0x00}
    );
    assert(raw->last_write == expected_on);

    driver.torqueOff();

    // Vérifier la trame de désactivation du couple
    const auto expected_off = Protocol::buildFrame(
        static_cast<uint8_t>(Instruction::Write),
        0x27,  // Registre torque OFF
        {0x00}
    );
    assert(raw->last_write == expected_off);
}

/**
 * @brief Test de l'encodage des commandes de mouvement servo.
 *
 * Vérifie que servoMove() encode correctement :
 * - L'ID du servo
 * - L'angle converti (90° -> 0x7F)
 * - La vitesse (1000 -> 0x03E8 en big-endian)
 */
static void test_servo_move_frame_encoding() {
    auto transport = std::make_unique<test_support::FakeTransport>();
    auto* raw = transport.get();
    Driver driver(std::move(transport));

    driver.open();
    driver.servoMove(5, 90, 1000);

    // Trame attendue : Write vers 0x40 avec [servo_id, angle_byte, speed_high, speed_low]
    const auto expected = Protocol::buildFrame(
        static_cast<uint8_t>(Instruction::Write),
        0x40,  // Registre position servo
        {
            5,       // ID du servo
            0x7F,    // Angle 90° converti
            0x03, 0xE8,  // Vitesse 1000 en big-endian
        }
    );
    assert(raw->last_write == expected);
}

/**
 * @brief Test de la validation des paramètres servoMove().
 *
 * Vérifie que servoMove() rejette les IDs de servo invalides
 * (doit être entre 1 et 18).
 */
static void test_servo_move_validation() {
    auto transport = std::make_unique<test_support::FakeTransport>();
    Driver driver(std::move(transport));

    bool thrown = false;
    try {
        driver.servoMove(0, 90, 1000);  // ID 0 invalide
    } catch (const std::invalid_argument&) {
        thrown = true;
    }
    assert(thrown);
}

/**
 * @brief Test de la lecture d'angle brut d'un servo.
 *
 * Simule une réponse de la carte et vérifie que readServoAngle()
 * retourne les bonnes données après décodage de la trame.
 */
static void test_read_servo_angle() {
    auto transport = std::make_unique<test_support::FakeTransport>();
    auto* raw = transport.get();

    // Simuler la réponse de la carte : trame Reply avec données [0x12, 0x34]
    raw->next_read = Protocol::buildFrame(
        static_cast<uint8_t>(Instruction::Reply),
        0x50,  // Registre angle servo
        {0x12, 0x34}
    );
    Driver driver(std::move(transport));

    driver.open();
    const auto response = driver.readServoAngle(7);

    // Vérifier que la commande de lecture a été envoyée
    const auto expected = Protocol::buildFrame(
        static_cast<uint8_t>(Instruction::Read),
        0x50,
        {7}  // ID du servo à lire
    );
    assert(raw->last_write == expected);

    // Vérifier que les données de réponse sont correctes
    assert(response == std::vector<uint8_t>({0x12, 0x34}));
}

/**
 * @brief Test de la lecture d'angle en degrés d'un servo.
 *
 * Teste la méthode readServoAngleDeg() qui convertit automatiquement
 * les données brutes en degrés.
 */
static void test_read_servo_angle_deg() {
    auto transport = std::make_unique<test_support::FakeTransport>();
    auto* raw = transport.get();

    // Simuler une réponse avec angle 90° (0x005A en big-endian)
    raw->next_read = Protocol::buildFrame(
        static_cast<uint8_t>(Instruction::Reply),
        0x50,
        {0x00, 0x5A}  // 90 en big-endian
    );
    Driver driver(std::move(transport));

    driver.open();
    const auto angle = driver.readServoAngleDeg(3);
    assert(angle == 90);
}

/**
 * @brief Test de la lecture complète d'état d'un servo.
 *
 * Teste readServoState() qui retourne une structure complète
 * avec ID, angle, vitesse et état du couple.
 */
static void test_read_servo_state() {
    auto transport = std::make_unique<test_support::FakeTransport>();
    auto* raw = transport.get();

    // Simuler une réponse avec angle 45° (0x002D)
    raw->next_read = Protocol::buildFrame(
        static_cast<uint8_t>(Instruction::Reply),
        0x50,
        {0x00, 0x2D}  // 45 en big-endian
    );
    Driver driver(std::move(transport));

    driver.open();
    const auto state = driver.readServoState(2);

    // Vérifier tous les champs de l'état
    assert(state.id == 2);
    assert(state.angle_deg == 45);
    assert(state.speed == 0);
    assert(state.torque_enabled);
}

/**
 * @brief Test de l'accès bas-niveau aux registres.
 *
 * Vérifie que les méthodes write() et read() fonctionnent
 * correctement pour l'accès direct aux registres.
 */
static void test_low_level_access() {
    auto transport = std::make_unique<test_support::FakeTransport>();
    auto* raw = transport.get();
    Driver driver(std::move(transport));

    driver.open();

    // Test écriture
    driver.write(0x50, {0xAA, 0xBB});
    assert(!raw->last_write.empty());

    // Test lecture avec réponse simulée
    raw->next_read = Protocol::buildFrame(
        static_cast<uint8_t>(Instruction::Reply),
        0x51,
        {0x77}
    );
    const auto response = driver.read(0x51, {0x01});
    assert(response == std::vector<uint8_t>({0x77}));
}

/**
 * @brief Test que le constructeur rejette un transport null.
 *
 * Vérifie que Driver(nullptr) lève une invalid_argument.
 */
static void test_null_transport_rejected() {
    bool thrown = false;
    try {
        Driver driver(nullptr);
        (void)driver;  // Éviter warning unused variable
    } catch (const std::invalid_argument&) {
        thrown = true;
    }
    assert(thrown);
}

/**
 * @brief Fonction principale des tests.
 *
 * Exécute tous les tests unitaires. En cas d'échec d'assertion,
 * le programme s'arrête avec un code d'erreur.
 */
int main() {
    test_open_close_passthrough();
    test_torque_commands();
    test_servo_move_frame_encoding();
    test_servo_move_validation();
    test_read_servo_angle();
    test_read_servo_angle_deg();
    test_read_servo_state();
    test_low_level_access();
    test_null_transport_rejected();
    return 0;
}
    );
    assert(raw->last_write == expected);
    assert(response == std::vector<uint8_t>({0x12, 0x34}));
}

static void test_read_servo_angle_deg() {
    auto transport = std::make_unique<test_support::FakeTransport>();
    auto* raw = transport.get();
    raw->next_read = Protocol::buildFrame(
        static_cast<uint8_t>(Instruction::Reply),
        0x50,
        {0x00, 0x5A}
    );
    Driver driver(std::move(transport));

    driver.open();
    const auto angle = driver.readServoAngleDeg(3);
    assert(angle == 90);
}

static void test_read_servo_state() {
    auto transport = std::make_unique<test_support::FakeTransport>();
    auto* raw = transport.get();
    raw->next_read = Protocol::buildFrame(
        static_cast<uint8_t>(Instruction::Reply),
        0x50,
        {0x00, 0x2D}
    );
    Driver driver(std::move(transport));

    driver.open();
    const auto state = driver.readServoState(2);
    assert(state.id == 2);
    assert(state.angle_deg == 45);
    assert(state.speed == 0);
    assert(state.torque_enabled);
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
    test_read_servo_angle_deg();
    test_read_servo_state();
    test_low_level_access();
    test_null_transport_rejected();
    return 0;
}