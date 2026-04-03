/**
 * @file test_protocol.cpp
 * @brief Tests unitaires pour la classe Protocol.
 *
 * Ce fichier teste toutes les fonctionnalités de la classe Protocol :
 * - Construction de trames valides
 * - Validation des trames reçues
 * - Calcul et vérification des checksums
 * - Encodage/décodage des entiers 16-bit
 * - Gestion des erreurs et limites
 */

#include <cassert>
#include <cstdint>
#include <stdexcept>
#include <vector>

#include "muto_link/protocol.hpp"

using muto_link::Instruction;
using muto_link::Protocol;

/**
 * @brief Test de construction réussie d'une trame.
 *
 * Vérifie que buildFrame() produit une trame correctement structurée
 * avec en-têtes, longueur, instruction, adresse, données, checksum et queue.
 */
static void test_build_frame_success() {
    const std::vector<uint8_t> data = {0x01, 0x02, 0x03};
    const auto frame = Protocol::buildFrame(static_cast<uint8_t>(Instruction::Write), 0x2B, data);

    // Vérifier la taille totale (8 octets d'en-tête + données)
    assert(frame.size() == data.size() + 8);

    // Vérifier les en-têtes
    assert(frame[0] == Protocol::kHeader1);
    assert(frame[1] == Protocol::kHeader2);

    // Vérifier la longueur totale
    assert(frame[2] == static_cast<uint8_t>(data.size() + 8));

    // Vérifier l'instruction et l'adresse
    assert(frame[3] == static_cast<uint8_t>(Instruction::Write));
    assert(frame[4] == 0x2B);

    // Vérifier la queue
    assert(frame[frame.size() - 2] == Protocol::kTail1);
    assert(frame[frame.size() - 1] == Protocol::kTail2);

    // Vérifier que la trame est auto-validée
    assert(Protocol::validateFrame(frame));
}

/**
 * @brief Test de rejet des instructions invalides.
 *
 * Vérifie que buildFrame() rejette les instructions non reconnues.
 */
static void test_build_frame_invalid_instruction() {
    bool thrown = false;
    try {
        (void)Protocol::buildFrame(0x99, 0x2B, {});  // Instruction invalide
    } catch (const std::invalid_argument&) {
        thrown = true;
    }
    assert(thrown);
}

/**
 * @brief Test de la limite de taille des données.
 *
 * Vérifie que buildFrame() rejette les données trop volumineuses
 * (dépassant kMaxData = 250 octets).
 */
static void test_build_frame_size_limit() {
    std::vector<uint8_t> data(Protocol::kMaxData + 1, 0xAA);

    bool thrown = false;
    try {
        (void)Protocol::buildFrame(static_cast<uint8_t>(Instruction::Write), 0x2B, data);
    } catch (const std::invalid_argument&) {
        thrown = true;
    }
    assert(thrown);
}

/**
 * @brief Test des échecs de validation de trame.
 *
 * Vérifie que validateFrame() détecte correctement :
 * - En-têtes corrompues
 * - Queues corrompues
 * - Checksums invalides
 * - Longueurs incorrectes
 */
static void test_validate_frame_failures() {
    const auto frame = Protocol::buildFrame(static_cast<uint8_t>(Instruction::Write), 0x2B, {0x01});

    // Test en-tête corrompu
    auto bad_header = frame;
    bad_header[0] = 0x54;  // Mauvais header1
    assert(!Protocol::validateFrame(bad_header));

    // Test queue corrompue
    auto bad_tail = frame;
    bad_tail[bad_tail.size() - 1] = 0xAB;  // Mauvaise queue
    assert(!Protocol::validateFrame(bad_tail));

    // Test checksum corrompu
    auto bad_checksum = frame;
    bad_checksum[bad_checksum.size() - 3] ^= 0x01;  // Inverser un bit du checksum
    assert(!Protocol::validateFrame(bad_checksum));

    // Test longueur incorrecte
    auto bad_length = frame;
    bad_length[2] = static_cast<uint8_t>(bad_length[2] + 1);  // Longueur fausse
    assert(!Protocol::validateFrame(bad_length));
}

/**
 * @brief Test de l'encodage et décodage des entiers 16-bit.
 *
 * Vérifie que packUint16BE() et unpackUint16BE() sont inverses
 * et que unpackUint16BE() valide la taille des données.
 */
static void test_pack_unpack_uint16() {
    // Test encodage/décodage normal
    const auto packed = Protocol::packUint16BE(0x1234);
    assert(packed.size() == 2);
    assert(packed[0] == 0x12);  // MSB
    assert(packed[1] == 0x34);  // LSB
    assert(Protocol::unpackUint16BE(packed) == 0x1234);

    // Test rejet des données trop courtes
    bool thrown = false;
    try {
        (void)Protocol::unpackUint16BE({0x12});  // Un seul octet
    } catch (const std::invalid_argument&) {
        thrown = true;
    }
    assert(thrown);
}

/**
 * @brief Test du calcul de checksum.
 *
 * Vérifie que checksum() produit le même résultat qu'un calcul manuel
 * selon l'algorithme : 255 - (somme % 256).
 */
static void test_checksum_matches_manual_calculation() {
    const std::vector<uint8_t> payload = {0x08, 0x01, 0x26, 0x00};
    const auto chk = Protocol::checksum(payload);

    // Calcul manuel de référence
    uint16_t sum = 0;
    for (uint8_t byte : payload) {
        sum += byte;
    }
    const auto expected = static_cast<uint8_t>(255 - (sum % 256));
    assert(chk == expected);
}

/**
 * @brief Fonction principale des tests.
 *
 * Exécute tous les tests unitaires du protocole.
 */
int main() {
    test_build_frame_success();
    test_build_frame_invalid_instruction();
    test_build_frame_size_limit();
    test_validate_frame_failures();
    test_pack_unpack_uint16();
    test_checksum_matches_manual_calculation();
    return 0;
}
    test_pack_unpack_uint16();
    test_checksum_matches_manual_calculation();
    return 0;
}