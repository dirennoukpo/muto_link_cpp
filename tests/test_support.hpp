#pragma once

/**
 * @file test_support.hpp
 * @brief Shared test utilities: a fake Transport implementation for the tests.
 *
 * Provides FakeTransport, a lightweight stand-in for the real serial Transport
 * so the Driver and Sensor unit tests can run without any physical hardware.
 * It records every operation performed on it and can replay pre-scripted bytes
 * to emulate the responses sent back by the MUTO board.
 */

#include <cstdint>
#include <stdexcept>
#include <vector>

#include "muto_link/transport.hpp"

namespace test_support {

/**
 * @brief Fake Transport implementation used by the unit tests.
 *
 * This class emulates the Transport interface so that unit tests can run
 * without any real hardware. It records every operation performed on it and
 * can return pre-defined bytes to simulate the responses sent back by the
 * MUTO board.
 *
 * It is used primarily to exercise the Driver and Sensor classes without
 * requiring a physical serial connection.
 */
class FakeTransport final : public muto_link::Transport {
public:
    /**
     * @brief Simulates opening the transport.
     *
     * Marks the transport as open; never throws.
     */
    void open() override { opened = true; }

    /**
     * @brief Simulates closing the transport.
     *
     * Marks the transport as closed; never throws.
     */
    void close() override { opened = false; }

    /**
     * @brief Simulates writing data.
     *
     * Records the written bytes and increments the call counter.
     * Throws if the transport is not open.
     *
     * @param data Bytes to "write"
     * @return Number of bytes "written" (always equal to data.size())
     * @throws std::runtime_error if the transport is not open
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
     * @brief Simulates reading data.
     *
     * Returns bytes from the configured next_read buffer, using a cursor to
     * emulate reading incrementally across successive calls.
     *
     * @param size Maximum number of bytes to read
     * @param timeout_sec Timeout (ignored by this implementation)
     * @return Bytes read from the simulated buffer
     * @throws std::runtime_error if the transport is not open
     */
    std::vector<uint8_t> read(std::size_t size, double timeout_sec = 0.0) override {
        if (!opened) {
            throw std::runtime_error("FakeTransport read: transport is closed");
        }

        last_read_size = size;
        last_read_timeout = timeout_sec;

        // If the cursor is past the end of the buffer, return empty
        if (read_cursor >= next_read.size()) {
            return {};
        }

        // Determine how many bytes are available and how many to take
        const std::size_t available = next_read.size() - read_cursor;
        const std::size_t count = (size < available) ? size : available;

        // Extract the requested chunk
        std::vector<uint8_t> chunk(
            next_read.begin() + static_cast<std::ptrdiff_t>(read_cursor),
            next_read.begin() + static_cast<std::ptrdiff_t>(read_cursor + count)
        );
        read_cursor += count;
        return chunk;
    }

    // === Simulated transport state ===

    /** @brief Whether the transport is currently open */
    bool opened{false};

    /** @brief Number of calls made to write() */
    std::size_t write_calls{0};

    /** @brief Bytes passed to the most recent write() */
    std::vector<uint8_t> last_write;

    /** @brief Size requested by the most recent read() */
    std::size_t last_read_size{0};

    /** @brief Timeout requested by the most recent read() */
    double last_read_timeout{0.0};

    /** @brief Bytes to return from the next read() call(s) */
    std::vector<uint8_t> next_read;

    /** @brief Current cursor position in next_read for incremental reads */
    std::size_t read_cursor{0};
};

} // namespace test_support