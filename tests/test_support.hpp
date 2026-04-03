#pragma once

#include <cstdint>
#include <stdexcept>
#include <vector>

#include "muto_link/transport.hpp"

namespace test_support {

class FakeTransport final : public muto_link::Transport {
public:
    void open() override { opened = true; }

    void close() override { opened = false; }

    std::size_t write(const std::vector<uint8_t>& data) override {
        if (!opened) {
            throw std::runtime_error("FakeTransport write: transport is closed");
        }

        write_calls += 1;
        last_write = data;
        return data.size();
    }

    std::vector<uint8_t> read(std::size_t size, double timeout_sec = 0.0) override {
        if (!opened) {
            throw std::runtime_error("FakeTransport read: transport is closed");
        }

        last_read_size = size;
        last_read_timeout = timeout_sec;

        if (read_cursor >= next_read.size()) {
            return {};
        }

        const std::size_t available = next_read.size() - read_cursor;
        const std::size_t count = (size < available) ? size : available;

        std::vector<uint8_t> chunk(
            next_read.begin() + static_cast<std::ptrdiff_t>(read_cursor),
            next_read.begin() + static_cast<std::ptrdiff_t>(read_cursor + count)
        );
        read_cursor += count;
        return chunk;
    }

    bool opened{false};
    std::size_t write_calls{0};
    std::size_t last_read_size{0};
    double last_read_timeout{0.0};
    std::vector<uint8_t> last_write;
    std::vector<uint8_t> next_read;
    std::size_t read_cursor{0};
};

} // namespace test_support