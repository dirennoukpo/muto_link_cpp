#pragma once

#include <cstdint>
#include <stdexcept>
#include <string>
#include <vector>

namespace muto_link {

class Transport {
public:
    virtual ~Transport() = default;

    virtual void open() = 0;
    virtual void close() = 0;
    virtual std::size_t write(const std::vector<uint8_t>& data) = 0;
    virtual std::vector<uint8_t> read(std::size_t size, double timeout_sec = 0.0) = 0;
};

// Stub USB serial implementation for architecture completeness.
// Replace internals with boost::asio or libserial for real hardware I/O.
class UsbSerial final : public Transport {
public:
    explicit UsbSerial(std::string port, int baud = 115200, double timeout_sec = 0.05)
        : port_(std::move(port)), baud_(baud), timeout_sec_(timeout_sec) {
        if (port_.empty()) {
            throw std::invalid_argument("UsbSerial port cannot be empty");
        }
        if (timeout_sec_ <= 0.0) {
            throw std::invalid_argument("UsbSerial timeout must be > 0");
        }
    }

    ~UsbSerial() override;

    void open() override;

    void close() override;

    std::size_t write(const std::vector<uint8_t>& data) override;

    std::vector<uint8_t> read(std::size_t size, double timeout_sec = 0.0) override;

private:
    std::string port_;
    int baud_;
    double timeout_sec_;
    int fd_{-1};
};

} // namespace muto_link
