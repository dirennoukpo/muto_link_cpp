/**
 * @file transport.cpp
 * @brief POSIX implementation of UsbSerial (declared in transport.hpp).
 *
 * Uses `fcntl`/`termios`/`select`/`unistd` to open a serial port, configure it
 * for raw 8N1 non-blocking I/O, and move bytes with proper timeout handling.
 */

#include "muto_link/transport.hpp"

#include "muto_link/errors.hpp"

#include <cerrno>
#include <chrono>
#include <cstring>
#include <stdexcept>
#include <string>

#include <fcntl.h>
#include <sys/select.h>
#include <termios.h>
#include <unistd.h>

namespace muto_link {
namespace {

/**
 * @brief Map an integer baud rate to its termios `speed_t` constant.
 */
speed_t toPosixBaud(int baud) {
    switch (baud) {
        case 9600:
            return B9600;
        case 19200:
            return B19200;
        case 38400:
            return B38400;
        case 57600:
            return B57600;
        case 115200:
            return B115200;
        case 230400:
            return B230400;
#ifdef B460800
        case 460800:
            return B460800;
#endif
        default:
            throw std::invalid_argument("UsbSerial unsupported baud rate");
    }
}

/**
 * @brief Build a TransportError carrying the current system error message.
 */
TransportError sysError(const std::string& context) {
    return TransportError(context + ": " + std::strerror(errno));
}

} // namespace

/**
 * @brief Destructor: closes the port, swallowing any exception.
 *
 * Exceptions must not escape a destructor, so close() failures are ignored here.
 */
UsbSerial::~UsbSerial() {
    try {
        close();
    } catch (...) {
    }
}

/**
 * @brief Open and configure the serial port.
 *
 * Steps:
 * 1. open the port non-blocking (`O_NONBLOCK`),
 * 2. read the current line settings (`tcgetattr`),
 * 3. switch to raw mode (`cfmakeraw`),
 * 4. set 8N1, enable receiver, ignore modem control lines,
 * 5. set the baud rate,
 * 6. disable hardware flow control (RTS/CTS),
 * 7. flush both buffers (`tcflush`).
 *
 * On any failure the file descriptor is closed and `errno` is preserved so the
 * thrown TransportError reports the original cause.
 */
void UsbSerial::open() {
    // Already open: nothing to do.
    if (fd_ >= 0) {
        return;
    }

    // Open read/write, without becoming the controlling terminal, non-blocking.
    fd_ = ::open(port_.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
    if (fd_ < 0) {
        throw sysError("UsbSerial open failed");
    }

    // Read the current port configuration.
    termios tty {};
    if (::tcgetattr(fd_, &tty) != 0) {
        const int saved_errno = errno;
        ::close(fd_);
        fd_ = -1;
        errno = saved_errno;
        throw sysError("UsbSerial tcgetattr failed");
    }

    // Raw mode: no canonical processing, echo, signals, etc.
    ::cfmakeraw(&tty);

    // Control flags: CLOCAL = ignore modem control lines, CREAD = enable receiver.
    tty.c_cflag |= (CLOCAL | CREAD);

    // No parity (clear PARENB).
    tty.c_cflag &= ~PARENB;

    // 1 stop bit (clear CSTOPB, which would select 2).
    tty.c_cflag &= ~CSTOPB;

    // 8 data bits: clear the size mask, then set CS8.
    tty.c_cflag &= ~CSIZE;
    tty.c_cflag |= CS8;

    // Disable hardware flow control (RTS/CTS).
    tty.c_cflag &= ~CRTSCTS;

    // Baud rate (input and output).
    const speed_t speed = toPosixBaud(baud_);
    if (::cfsetispeed(&tty, speed) != 0 || ::cfsetospeed(&tty, speed) != 0) {
        const int saved_errno = errno;
        ::close(fd_);
        fd_ = -1;
        errno = saved_errno;
        throw sysError("UsbSerial baud configuration failed");
    }

    // Non-blocking read semantics at the termios level: VMIN=0, VTIME=0.
    // Timeouts are enforced by select() in read() instead.
    tty.c_cc[VMIN] = 0;
    tty.c_cc[VTIME] = 0;

    // Apply the new configuration immediately.
    if (::tcsetattr(fd_, TCSANOW, &tty) != 0) {
        const int saved_errno = errno;
        ::close(fd_);
        fd_ = -1;
        errno = saved_errno;
        throw sysError("UsbSerial tcsetattr failed");
    }

    // Discard any stale bytes in the input and output buffers.
    if (::tcflush(fd_, TCIOFLUSH) != 0) {
        const int saved_errno = errno;
        ::close(fd_);
        fd_ = -1;
        errno = saved_errno;
        throw sysError("UsbSerial flush failed");
    }
}

/**
 * @brief Close the serial port.
 *
 * Safe to call multiple times. The descriptor is set to -1 before the actual
 * `::close` so the object is left in a consistent state.
 */
void UsbSerial::close() {
    if (fd_ >= 0) {
        const int local_fd = fd_;
        fd_ = -1;
        ::close(local_fd);
    }
}

/**
 * @brief Write the whole buffer, then block until it has been transmitted.
 *
 * Handles interrupted writes (`EINTR`) by retrying, and calls `tcdrain` so the
 * call returns only once the bytes have actually left the UART.
 */
std::size_t UsbSerial::write(const std::vector<uint8_t>& data) {
    if (fd_ < 0) {
        throw TransportError("UsbSerial write: port is closed");
    }

    // Loop until every byte has been accepted by the OS.
    std::size_t total_written = 0;
    while (total_written < data.size()) {
        const ssize_t n = ::write(
            fd_,
            data.data() + total_written,
            data.size() - total_written
        );

        // Handle errors and interruptions.
        if (n < 0) {
            if (errno == EINTR) {
                continue;  // Interrupted by a signal: retry.
            }
            throw sysError("UsbSerial write failed");
        }

        total_written += static_cast<std::size_t>(n);
    }

    // Wait for the output buffer to be fully transmitted.
    if (::tcdrain(fd_) != 0) {
        throw sysError("UsbSerial drain failed");
    }

    return total_written;
}

/**
 * @brief Read up to @p size bytes, bounded by a timeout.
 *
 * Uses `select()` with an absolute deadline so the call never blocks longer
 * than requested. Returns as soon as @p size bytes have arrived, or whatever
 * has been received when the deadline passes.
 */
std::vector<uint8_t> UsbSerial::read(std::size_t size, double timeout_sec) {
    if (fd_ < 0) {
        throw TransportError("UsbSerial read: port is closed");
    }

    if (size == 0) {
        return {};
    }

    // Use the per-call timeout if given, otherwise the transport default.
    const double effective_timeout = (timeout_sec > 0.0) ? timeout_sec : timeout_sec_;
    auto deadline = std::chrono::steady_clock::now() + std::chrono::duration<double>(effective_timeout);

    std::vector<uint8_t> buffer;
    buffer.reserve(size);

    // Keep reading until we have all requested bytes or the deadline passes.
    while (buffer.size() < size) {
        const auto now = std::chrono::steady_clock::now();
        if (now >= deadline) {
            break;  // Deadline reached.
        }

        // Remaining time until the deadline, as a timeval for select().
        const auto remaining = std::chrono::duration_cast<std::chrono::microseconds>(deadline - now);
        timeval tv {};
        tv.tv_sec = static_cast<time_t>(remaining.count() / 1000000);
        tv.tv_usec = static_cast<suseconds_t>(remaining.count() % 1000000);

        // Watch the port for readability.
        fd_set readfds;
        FD_ZERO(&readfds);
        FD_SET(fd_, &readfds);

        // Wait until the port has data or the timeout elapses.
        const int ready = ::select(fd_ + 1, &readfds, nullptr, nullptr, &tv);
        if (ready < 0) {
            if (errno == EINTR) {
                continue;  // Interrupted by a signal: retry.
            }
            throw sysError("UsbSerial select failed");
        }

        if (ready == 0) {
            break;  // select() timed out with no data.
        }

        // Read whatever is available (bounded by what we still need).
        uint8_t temp[256];
        const std::size_t to_read = (size - buffer.size() < sizeof(temp)) ? (size - buffer.size()) : sizeof(temp);
        const ssize_t n = ::read(fd_, temp, to_read);

        if (n < 0) {
            if (errno == EINTR) {
                continue;  // Interrupted by a signal: retry.
            }
            throw sysError("UsbSerial read failed");
        }

        if (n == 0) {
            break;  // End of file / port hung up.
        }

        buffer.insert(buffer.end(), temp, temp + n);
    }

    return buffer;
}

} // namespace muto_link
