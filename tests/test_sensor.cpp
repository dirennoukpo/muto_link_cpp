/**
 * @file test_sensor.cpp
 * @brief Tests unitaires pour la classe Sensor.
 *
 * Ce fichier teste toutes les fonctionnalités de la classe Sensor :
 * - Fonctions de conversion des données IMU (degrés, G, m/s², °/s)
 * - Lecture des angles d'Euler fusionnés
 * - Lecture des données brutes IMU 9-axes
 * - Conversion automatique en unités physiques
 * - Gestion des erreurs de réponse
 */

#include <cassert>
#include <cstdint>
#include <cmath>
#include <memory>

#include "muto_link/sensor.hpp"

#include "test_support.hpp"

using muto_link::Instruction;
using muto_link::Protocol;
using muto_link::Sensor;

/**
 * @brief Test des fonctions de conversion des données IMU.
 *
 * Vérifie que les fonctions de conversion produisent les bonnes valeurs :
 * - toDegrees() : LSB vers degrés (facteur 100)
 * - toG() : LSB vers unités G (facteur 8192)
 * - toMs2() : LSB vers m/s² (combine toG() et gravité)
 * - toDegPerSec() : LSB vers °/s (facteur 16.4)
 */
static void test_conversion_helpers() {
    // Test conversion angles
    assert(Sensor::toDegrees(0x0064) == 1.0f);    // 100 LSB = 1°
    assert(Sensor::toDegrees(0xFF9C) == -1.0f);   // -100 LSB = -1°

    // Test conversion accélération
    assert(Sensor::toG(0x2000) == 1.0f);         // 8192 LSB = 1G
    assert(Sensor::toG(0xE000) == -1.0f);        // -8192 LSB = -1G

    // Test conversion m/s² (1G = 9.80665 m/s²)
    const float ms2 = Sensor::toMs2(0x2000);
    assert(std::fabs(ms2 - Sensor::kGravityMs2) < 1e-4f);

    // Test conversion vitesse angulaire
    assert(Sensor::toDegPerSec(0x0010) == (16.0f / Sensor::kGyroScale));
    assert(Sensor::toDegPerSec(0xFFF0) == (-16.0f / Sensor::kGyroScale));
}

/**
 * @brief Test de lecture des angles d'Euler bruts.
 *
 * Vérifie que getImuAngle() :
 * - Envoie la bonne commande de lecture (registre 0x60, 7 octets)
 * - Décode correctement les 3 angles (big-endian) et la température
 */
static void test_get_imu_angle() {
    auto transport = std::make_unique<test_support::FakeTransport>();
    auto* raw = transport.get();

    // Simuler réponse : roll=0x005A, pitch=0x012C, yaw=0x0258, temp=0x25
    raw->next_read = Protocol::buildFrame(
        static_cast<uint8_t>(Instruction::Reply),
        0x60,  // Registre angles IMU
        {0x00, 0x5A, 0x01, 0x2C, 0x02, 0x58, 0x25}
    );
    Sensor sensor(std::move(transport));

    sensor.open();
    const auto imu = sensor.getImuAngle();

    // Vérifier la commande envoyée
    const auto expected_request = Protocol::buildFrame(
        static_cast<uint8_t>(Instruction::Read),
        0x60,
        {0x07}  // Demander 7 octets
    );
    assert(raw->last_write == expected_request);

    // Vérifier les valeurs décodées
    assert(imu.roll == 0x005A);
    assert(imu.pitch == 0x012C);
    assert(imu.yaw == 0x0258);
    assert(imu.temperature == 0x25);
}

/**
 * @brief Test de lecture des angles d'Euler en degrés.
 *
 * Vérifie que getImuAngleDegrees() convertit automatiquement
 * les valeurs brutes en degrés et température en °C.
 */
static void test_get_imu_angle_degrees() {
    auto transport = std::make_unique<test_support::FakeTransport>();
    auto* raw = transport.get();

    // Simuler réponse : roll=1°, pitch=-1°, yaw=0°, temp=26°C
    raw->next_read = Protocol::buildFrame(
        static_cast<uint8_t>(Instruction::Reply),
        0x60,
        {0x00, 0x64, 0xFF, 0x9C, 0x00, 0x00, 0x1A}
    );
    Sensor sensor(std::move(transport));

    sensor.open();
    const auto angles = sensor.getImuAngleDegrees();

    // Vérifier les conversions
    assert(angles.roll == 1.0f);
    assert(angles.pitch == -1.0f);
    assert(angles.yaw == 0.0f);
    assert(angles.temperature_c == 0x1A);
}

/**
 * @brief Test de lecture des données brutes IMU 9-axes.
 *
 * Vérifie que getRawImuData() :
 * - Envoie la bonne commande (registre 0x61, 18 octets)
 * - Décode correctement les 9 axes en big-endian 16-bit
 */
static void test_get_raw_imu_data() {
    auto transport = std::make_unique<test_support::FakeTransport>();
    auto* raw = transport.get();

    // Simuler réponse avec 9 valeurs de test (1 à 9)
    raw->next_read = Protocol::buildFrame(
        static_cast<uint8_t>(Instruction::Reply),
        0x61,  // Registre données brutes IMU
        {
            0x00, 0x01,  // accel_x = 1
            0x00, 0x02,  // accel_y = 2
            0x00, 0x03,  // accel_z = 3
            0x00, 0x04,  // gyro_x = 4
            0x00, 0x05,  // gyro_y = 5
            0x00, 0x06,  // gyro_z = 6
            0x00, 0x07,  // mag_x = 7
            0x00, 0x08,  // mag_y = 8
            0x00, 0x09   // mag_z = 9
        }
    );
    Sensor sensor(std::move(transport));

    sensor.open();
    const auto imu = sensor.getRawImuData();

    // Vérifier la commande envoyée
    const auto expected_request = Protocol::buildFrame(
        static_cast<uint8_t>(Instruction::Read),
        0x61,
        {0x12}  // Demander 18 octets (0x12 = 18)
    );
    assert(raw->last_write == expected_request);

    // Vérifier toutes les valeurs décodées
    assert(imu.accel_x == 1);
    assert(imu.accel_y == 2);
    assert(imu.accel_z == 3);
    assert(imu.gyro_x == 4);
    assert(imu.gyro_y == 5);
    assert(imu.gyro_z == 6);
    assert(imu.mag_x == 7);
    assert(imu.mag_y == 8);
    assert(imu.mag_z == 9);
}

/**
 * @brief Test de lecture des données IMU en unités physiques.
 *
 * Vérifie que getImuPhysical() convertit automatiquement toutes
 * les valeurs brutes en unités physiques (m/s², °/s, etc.).
 */
static void test_get_imu_physical() {
    auto transport = std::make_unique<test_support::FakeTransport>();
    auto* raw = transport.get();

    // Simuler réponse avec valeurs de test connues
    raw->next_read = Protocol::buildFrame(
        static_cast<uint8_t>(Instruction::Reply),
        0x61,
        {
            0x20, 0x00,  // accel_x = +1G
            0xE0, 0x00,  // accel_y = -1G
            0x00, 0x00,  // accel_z = 0
            0x00, 0x10,  // gyro_x = +16 LSB
            0xFF, 0xF0,  // gyro_y = -16 LSB
            0x00, 0x00,  // gyro_z = 0
            0x00, 0x01,  // mag_x = +1
            0xFF, 0xFF,  // mag_y = -1
            0x00, 0x02   // mag_z = +2
        }
    );
    Sensor sensor(std::move(transport));

    sensor.open();
    const auto imu = sensor.getImuPhysical();

    // Vérifier les conversions physiques
    assert(std::fabs(imu.accel_x_ms2 - Sensor::kGravityMs2) < 1e-4f);  // +1G
    assert(std::fabs(imu.accel_y_ms2 + Sensor::kGravityMs2) < 1e-4f);  // -1G
    assert(imu.gyro_x_dps == (16.0f / Sensor::kGyroScale));           // +16 LSB
    assert(imu.gyro_y_dps == (-16.0f / Sensor::kGyroScale));          // -16 LSB
    assert(imu.mag_x_raw == 1.0f);                                    // +1 (pas de conversion)
    assert(imu.mag_y_raw == -1.0f);                                   // -1 (pas de conversion)
    assert(imu.mag_z_raw == 2.0f);                                    // +2 (pas de conversion)
}

/**
 * @brief Test de gestion des réponses trop courtes.
 *
 * Vérifie que les méthodes de lecture rejettent les réponses
 * qui ne contiennent pas assez de données.
 */
static void test_sensor_short_response() {
    auto transport = std::make_unique<test_support::FakeTransport>();
    auto* raw = transport.get();

    // Simuler une réponse trop courte (seulement en-tête partiel)
    raw->next_read = {0x55, 0x00, 0x08};
    Sensor sensor(std::move(transport));

    sensor.open();

    bool thrown = false;
    try {
        (void)sensor.getImuAngle();  // Devrait échouer avec réponse incomplète
    } catch (const std::runtime_error&) {
        thrown = true;
    }
    assert(thrown);
}

/**
 * @brief Fonction principale des tests.
 *
 * Exécute tous les tests unitaires de la classe Sensor.
 */
int main() {
    test_conversion_helpers();
    test_get_imu_angle();
    test_get_imu_angle_degrees();
    test_get_raw_imu_data();
    test_get_imu_physical();
    test_sensor_short_response();
    return 0;
}
        (void)sensor.getImuAngle();
    } catch (const std::runtime_error&) {
        thrown = true;
    }
    assert(thrown);
}

int main() {
    test_conversion_helpers();
    test_get_imu_angle();
    test_get_imu_angle_degrees();
    test_get_raw_imu_data();
    test_get_imu_physical();
    test_sensor_short_response();
    return 0;
}