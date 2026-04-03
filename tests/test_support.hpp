#pragma once

#include <cstdint>
#include <stdexcept>
#include <vector>

#include "muto_link/transport.hpp"

namespace test_support {

/**
 * @brief Implémentation factice du transport pour les tests unitaires.
 *
 * Cette classe simule l'interface Transport pour permettre les tests
 * unitaires sans matériel réel. Elle enregistre toutes les opérations
 * et peut retourner des données prédéfinies pour simuler les réponses
 * de la carte MUTO.
 *
 * Utilisée principalement pour tester les classes Driver et Sensor
 * sans nécessiter de connexion série physique.
 */
class FakeTransport final : public muto_link::Transport {
public:
    /**
     * @brief Simule l'ouverture du transport.
     *
     * Marque le transport comme ouvert et ne lève pas d'exception.
     */
    void open() override { opened = true; }

    /**
     * @brief Simule la fermeture du transport.
     *
     * Marque le transport comme fermé et ne lève pas d'exception.
     */
    void close() override { opened = false; }

    /**
     * @brief Simule l'écriture de données.
     *
     * Enregistre les données écrites et incrémente le compteur d'appels.
     * Lève une exception si le transport n'est pas ouvert.
     *
     * @param data Données à "écrire"
     * @return Nombre d'octets "écrits" (toujours égal à data.size())
     * @throws std::runtime_error si le transport n'est pas ouvert
     */
    std::size_t write(const std::vector<uint8_t>& data) override {
        if (!opened) {
            throw std::runtime_error("FakeTransport write: transport is closed");
        }

        write_calls += 1;
        last_write = data;
        return data.size();
    }

    /**
     * @brief Simule la lecture de données.
     *
     * Retourne des données depuis le buffer next_read configuré.
     * Utilise un curseur pour simuler la lecture progressive.
     *
     * @param size Nombre maximum d'octets à lire
     * @param timeout_sec Timeout (ignoré dans cette implémentation)
     * @return Données lues depuis le buffer simulé
     * @throws std::runtime_error si le transport n'est pas ouvert
     */
    std::vector<uint8_t> read(std::size_t size, double timeout_sec = 0.0) override {
        if (!opened) {
            throw std::runtime_error("FakeTransport read: transport is closed");
        }

        last_read_size = size;
        last_read_timeout = timeout_sec;

        // Si on a dépassé le buffer, retourner vide
        if (read_cursor >= next_read.size()) {
            return {};
        }

        // Calculer combien d'octets disponibles et combien en prendre
        const std::size_t available = next_read.size() - read_cursor;
        const std::size_t count = (size < available) ? size : available;

        // Extraire le chunk demandé
        std::vector<uint8_t> chunk(
            next_read.begin() + static_cast<std::ptrdiff_t>(read_cursor),
            next_read.begin() + static_cast<std::ptrdiff_t>(read_cursor + count)
        );
        read_cursor += count;
        return chunk;
    }

    // === État du transport simulé ===

    /** @brief État d'ouverture du transport */
    bool opened{false};

    /** @brief Nombre d'appels à write() */
    std::size_t write_calls{0};

    /** @brief Dernières données écrites */
    std::vector<uint8_t> last_write;

    /** @brief Taille demandée lors du dernier read() */
    std::size_t last_read_size{0};

    /** @brief Timeout demandé lors du dernier read() */
    double last_read_timeout{0.0};

    /** @brief Données à retourner lors du prochain read() */
    std::vector<uint8_t> next_read;

    /** @brief Position actuelle dans next_read pour la lecture progressive */
    std::size_t read_cursor{0};
};

} // namespace test_support
    std::size_t write_calls{0};
    std::size_t last_read_size{0};
    double last_read_timeout{0.0};
    std::vector<uint8_t> last_write;
    std::vector<uint8_t> next_read;
    std::size_t read_cursor{0};
};

} // namespace test_support