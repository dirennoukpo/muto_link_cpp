#include "muto_link/transport.hpp"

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

std::runtime_error sysError(const std::string& context) {
    return std::runtime_error(context + ": " + std::strerror(errno));
}

} // namespace

UsbSerial::~UsbSerial() {
    try {
        close();
    } catch (...) {
    }
}

void UsbSerial::open() {
    if (fd_ >= 0) {
        return;
    }

    fd_ = ::open(port_.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
    if (fd_ < 0) {
        throw sysError("UsbSerial open failed");
    }

    termios tty {};
    if (::tcgetattr(fd_, &tty) != 0) {
        const int saved_errno = errno;
        ::close(fd_);
        fd_ = -1;
        errno = saved_errno;
        throw sysError("UsbSerial tcgetattr failed");
    }

    ::cfmakeraw(&tty);
    tty.c_cflag |= (CLOCAL | CREAD);
    tty.c_cflag &= ~PARENB;
    tty.c_cflag &= ~CSTOPB;
    tty.c_cflag &= ~CSIZE;
    tty.c_cflag |= CS8;
    tty.c_cflag &= ~CRTSCTS;

    const speed_t speed = toPosixBaud(baud_);
    if (::cfsetispeed(&tty, speed) != 0 || ::cfsetospeed(&tty, speed) != 0) {
        const int saved_errno = errno;
        ::close(fd_);
        fd_ = -1;
        errno = saved_errno;
        throw sysError("UsbSerial baud configuration failed");
    }

    tty.c_cc[VMIN] = 0;
    tty.c_cc[VTIME] = 0;

    if (::tcsetattr(fd_, TCSANOW, &tty) != 0) {
        const int saved_errno = errno;
        ::close(fd_);
        fd_ = -1;
        errno = saved_errno;
        throw sysError("UsbSerial tcsetattr failed");
    }

    if (::tcflush(fd_, TCIOFLUSH) != 0) {
        const int saved_errno = errno;
        ::close(fd_);
        fd_ = -1;
        errno = saved_errno;
        throw sysError("UsbSerial flush failed");
    }
}

void UsbSerial::close() {
    if (fd_ >= 0) {
        const int local_fd = fd_;
        fd_ = -1;
        ::close(local_fd);
    }
}

std::size_t UsbSerial::write(const std::vector<uint8_t>& data) {
    if (fd_ < 0) {
        throw std::runtime_error("UsbSerial write: port is closed");
    }

    std::size_t total_written = 0;
    while (total_written < data.size()) {
        const ssize_t n = ::write(
            fd_,
            data.data() + total_written,
            data.size() - total_written
        );

        if (n < 0) {
            if (errno == EINTR) {
                continue;
            }
            throw sysError("UsbSerial write failed");
        }

        total_written += static_cast<std::size_t>(n);
    }

    if (::tcdrain(fd_) != 0) {
        throw sysError("UsbSerial drain failed");
    }

    return total_written;
}

std::vector<uint8_t> UsbSerial::read(std::size_t size, double timeout_sec) {
    if (fd_ < 0) {
        throw std::runtime_error("UsbSerial read: port is closed");
    }

    if (size == 0) {
        return {};
    }

    const double effective_timeout = (timeout_sec > 0.0) ? timeout_sec : timeout_sec_;
    auto deadline = std::chrono::steady_clock::now() + std::chrono::duration<double>(effective_timeout);

    std::vector<uint8_t> buffer;
    buffer.reserve(size);

    while (buffer.size() < size) {
        const auto now = std::chrono::steady_clock::now();
        if (now >= deadline) {
            break;
        }

        const auto remaining = std::chrono::duration_cast<std::chrono::microseconds>(deadline - now);
        timeval tv {};
        tv.tv_sec = static_cast<time_t>(remaining.count() / 1000000);
        tv.tv_usec = static_cast<suseconds_t>(remaining.count() % 1000000);

        fd_set readfds;
        FD_ZERO(&readfds);
        FD_SET(fd_, &readfds);

        const int ready = ::select(fd_ + 1, &readfds, nullptr, nullptr, &tv);
        if (ready < 0) {
            if (errno == EINTR) {
                continue;
            }
            throw sysError("UsbSerial select failed");
        }

        if (ready == 0) {
            break;
        }

        uint8_t temp[256];
        const std::size_t to_read = (size - buffer.size() < sizeof(temp)) ? (size - buffer.size()) : sizeof(temp);
        const ssize_t n = ::read(fd_, temp, to_read);

        if (n < 0) {
            if (errno == EINTR) {
                continue;
            }
            throw sysError("UsbSerial read failed");
        }

        if (n == 0) {
            break;
        }

        buffer.insert(buffer.end(), temp, temp + n);
    }

    return buffer;
}

} // namespace muto_link
