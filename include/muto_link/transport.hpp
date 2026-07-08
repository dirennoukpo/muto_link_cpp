#pragma once

/**
 * @file transport.hpp
 * @brief Serial transport layer: the abstract Transport interface and its
 *        POSIX UsbSerial implementation.
 *
 * The transport is the lowest layer of the library (see the Architecture guide,
 * docs/architecture.md). It knows nothing about the MUTO frame
 * format; it only moves raw bytes across a serial link. Higher layers
 * (Protocol, Driver, Sensor) sit on top of it.
 *
 * Because Driver and Sensor accept any Transport through a
 * `std::unique_ptr<Transport>`, they can be exercised in unit tests with a
 * fake in-memory transport instead of real hardware. This is the dependency
 * injection that makes the whole library testable.
 *
 * @see muto_link::Transport
 * @see muto_link::UsbSerial
 */

#include <cstdint>
#include <stdexcept>
#include <string>
#include <vector>

#include "muto_link/export.hpp"

namespace muto_link {

/**
 * @brief Abstract interface for the communication transport layer.
 *
 * Every transport (USB serial, UART, an in-memory test double, ...) implements
 * this interface so that the upper layers can talk to the MUTO board without
 * caring about the concrete link.
 *
 * A transport is responsible for:
 * - opening and closing the connection to the device,
 * - sending raw bytes,
 * - receiving raw bytes,
 * - honouring read timeouts.
 *
 * The common interface is what enables abstraction and testability: the
 * Driver/Sensor classes depend on `Transport`, not on `UsbSerial`, so a
 * `test_support::FakeTransport` can be injected in unit tests.
 */
class MUTO_LINK_API Transport {
public:
    virtual ~Transport() = default;

    /**
     * @brief Open the transport connection.
     *
     * Establishes the link with the device (opens the serial port, configures
     * its parameters, ...). Must be called before any read/write operation.
     *
     * @throws std::runtime_error if opening fails.
     */
    virtual void open() = 0;

    /**
     * @brief Close the transport connection.
     *
     * Releases resources and closes the link. Safe to call multiple times.
     */
    virtual void close() = 0;

    /**
     * @brief Send raw bytes over the transport.
     *
     * Writes the whole buffer, looping until every byte has been handed to the
     * OS. This call is synchronous: it returns only once the data has actually
     * been pushed out.
     *
     * @param data Bytes to send.
     * @return Number of bytes actually sent (equal to `data.size()`).
     *
     * @throws std::runtime_error if sending fails.
     */
    virtual std::size_t write(const std::vector<uint8_t>& data) = 0;

    /**
     * @brief Receive raw bytes from the transport.
     *
     * Reads up to @p size bytes, bounded by a timeout. If the timeout elapses
     * before all requested bytes arrive, the bytes received so far are
     * returned (which may be fewer than @p size, or even empty).
     *
     * @param size Number of bytes to read.
     * @param timeout_sec Timeout in seconds. `0` means "use the transport's
     *                    default timeout".
     * @return Bytes received (possibly fewer than @p size on timeout).
     *
     * @throws std::runtime_error if reading fails.
     */
    virtual std::vector<uint8_t> read(std::size_t size, double timeout_sec = 0.0) = 0;
};

/**
 * @brief Serial-port (USB/UART) implementation of Transport.
 *
 * Concrete transport that talks to the MUTO board over a native USB or UART
 * serial link using standard POSIX APIs (`fcntl`, `termios`, `select`).
 *
 * Features:
 * - opens/closes the serial port and configures it (raw mode, 8N1, no flow
 *   control),
 * - non-blocking reads with a per-call or default timeout,
 * - robust handling of interrupted system calls (`EINTR`),
 * - RAII: the destructor closes the port automatically.
 *
 * Supported baud rates: 9600, 19200, 38400, 57600, 115200, 230400, 460800
 * (460800 is platform-dependent).
 *
 * @note POSIX only. Windows is not currently supported by this transport.
 *
 * Example:
 * @code
 * auto transport = std::make_unique<UsbSerial>("/dev/ttyUSB0", 115200);
 * transport->open();
 * // A valid "torque on" frame (register 0x26): header, LEN=9, Write, ADDR,
 * // data 0x00, checksum 0xCF, tail.
 * transport->write({0x55, 0x00, 0x09, 0x01, 0x26, 0x00, 0xCF, 0x00, 0xAA});
 * auto data = transport->read(10);
 * transport->close();
 * @endcode
 */
class MUTO_LINK_API UsbSerial final : public Transport {
public:
    /**
     * @brief Construct a USB/UART serial transport.
     *
     * @param port Serial port path (e.g. "/dev/ttyUSB0" or "/dev/ttyACM0" on
     *             Linux, "COM3" on Windows).
     * @param baud Baud rate (default 115200). Must be one of the supported
     *             rates listed in the class description.
     * @param timeout_sec Default read timeout in seconds. Must be > 0
     *                    (default 0.05 s = 50 ms).
     *
     * @throws std::invalid_argument if @p port is empty or @p timeout_sec <= 0.
     *
     * @note The constructor only validates and stores parameters; the port is
     *       not opened until open() is called.
     */
    explicit UsbSerial(std::string port, int baud = 115200, double timeout_sec = 0.05)
        : port_(std::move(port)), baud_(baud), timeout_sec_(timeout_sec) {
        if (port_.empty()) {
            throw std::invalid_argument("UsbSerial port cannot be empty");
        }
        if (timeout_sec_ <= 0.0) {
            throw std::invalid_argument("UsbSerial timeout must be > 0");
        }
    }

    /**
     * @brief Destructor. Closes the port automatically if still open.
     */
    ~UsbSerial() override;

    /**
     * @brief Open the serial port and configure its line settings.
     *
     * Applied configuration:
     * - raw mode (no line discipline processing),
     * - no parity, 1 stop bit, 8 data bits (8N1),
     * - no hardware flow control (RTS/CTS),
     * - non-blocking reads.
     *
     * Calling open() on an already-open port is a no-op.
     *
     * @throws std::runtime_error (TransportError) if opening or configuring the
     *         port fails.
     */
    void open() override;

    /**
     * @brief Close the serial port and release the file descriptor.
     *
     * Safe to call multiple times.
     */
    void close() override;

    /**
     * @brief Send bytes over the serial port.
     *
     * Writes the entire buffer (retrying on `EINTR`), then waits for the output
     * buffer to be fully transmitted (`tcdrain`) before returning.
     *
     * @param data Bytes to send.
     * @return Number of bytes sent (equal to `data.size()`).
     *
     * @throws std::runtime_error (TransportError) if the port is closed or the
     *         write fails.
     */
    std::size_t write(const std::vector<uint8_t>& data) override;

    /**
     * @brief Receive bytes from the serial port, bounded by a timeout.
     *
     * Reads up to @p size bytes. Uses `select()` with a deadline so the call
     * never blocks indefinitely; if the deadline is reached, whatever has been
     * received so far is returned (possibly fewer than @p size bytes, or empty).
     *
     * @param size Number of bytes to read.
     * @param timeout_sec Timeout in seconds. `0` means "use the transport's
     *                    default timeout" (the value passed to the constructor).
     * @return Bytes received (possibly fewer than @p size on timeout).
     *
     * @throws std::runtime_error (TransportError) if the port is closed or the
     *         read fails.
     */
    std::vector<uint8_t> read(std::size_t size, double timeout_sec = 0.0) override;

private:
    std::string port_;          ///< Serial port path.
    int baud_;                  ///< Baud rate.
    double timeout_sec_;        ///< Default read timeout (seconds).
    int fd_{-1};                ///< OS file descriptor (-1 = closed).
};

} // namespace muto_link
