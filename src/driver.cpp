/**
 * @file driver.cpp
 * @brief Implementation of the high-level servo Driver declared in driver.hpp.
 *
 * Each public method turns a servo command into a protocol frame, sends it via
 * the owned transport, and (for reads) parses and validates the reply.
 */

#include "muto_link/driver.hpp"

#include <cmath>
#include <stdexcept>

#include "muto_link/errors.hpp"

namespace muto_link {

/**
 * @brief Construct a Driver with default options.
 *
 * Delegates to the options-taking constructor with a default-constructed
 * DriverOptions.
 */
Driver::Driver(std::unique_ptr<Transport> transport)
    : Driver(std::move(transport), DriverOptions {}) {}

/**
 * @brief Construct a Driver with explicit options.
 */
Driver::Driver(std::unique_ptr<Transport> transport, DriverOptions options)
    : transport_(std::move(transport)), options_(options) {
    if (!transport_) {
        throw std::invalid_argument("Driver requires a non-null transport");
    }
    if (options_.read_timeout_sec <= 0.0) {
        throw std::invalid_argument("DriverOptions.read_timeout_sec must be > 0");
    }
    // A retry count below 1 would mean "never try": clamp it to at least one attempt.
    if (options_.retry_count < 1) {
        options_.retry_count = 1;
    }
}

/**
 * @brief Open the transport connection (delegated to the underlying transport).
 */
void Driver::open() {
    transport_->open();
}

/**
 * @brief Close the transport connection (delegated to the underlying transport).
 */
void Driver::close() {
    transport_->close();
}

/**
 * @brief Enable torque on all servos.
 *
 * Sends a Write frame to the torque register with a single 0x00 data byte
 * (meaning "enable").
 */
void Driver::torqueOn() {
    const auto frame = Protocol::buildFrame(
        static_cast<uint8_t>(Instruction::Write), kRegTorque, {0x00});
    transport_->write(frame);
}

/**
 * @brief Disable torque on all servos.
 *
 * Sends a Write frame to the torque-off register.
 */
void Driver::torqueOff() {
    const auto frame = Protocol::buildFrame(
        static_cast<uint8_t>(Instruction::Write), kRegTorqueOff, {0x00});
    transport_->write(frame);
}

/**
 * @brief Move a servo to a target angle.
 *
 * Angle conversion:
 * - user range:     [-90°, +90°]
 * - protocol range: [-128, +127] (signed 8-bit)
 * - mapping:        protocol = angle * (128 or 127) / 90, rounded
 *
 * Command data layout:
 * @code
 * [SERVO_ID] [ANGLE_BYTE] [SPEED_HIGH] [SPEED_LOW]
 * @endcode
 */
void Driver::servoMove(uint8_t servo_id, int16_t angle_deg, uint16_t speed) {
    // Validate the servo id.
    if (servo_id < 1 || servo_id > 18) {
        throw std::invalid_argument("Driver::servoMove servo_id must be between 1 and 18");
    }

    // Clamp the angle to the supported [-90°, +90°] range.
    int16_t clamped_angle = angle_deg;
    if (clamped_angle < -90) {
        clamped_angle = -90;
    } else if (clamped_angle > 90) {
        clamped_angle = 90;
    }

    // Convert the angle to the protocol's signed 8-bit representation.
    // Positive angles scale by 127/90, negative angles by 128/90; the +/-45
    // term performs round-half-away-from-zero for the integer division.
    int16_t protocol_angle = 0;
    if (clamped_angle < 0) {
        protocol_angle = static_cast<int16_t>((clamped_angle * 128 + (clamped_angle > 0 ? 45 : -45)) / 90);
    } else {
        protocol_angle = static_cast<int16_t>((clamped_angle * 127 + 45) / 90);
    }

    // Keep the low byte of the signed value (two's-complement representation).
    const uint8_t angle_byte = static_cast<uint8_t>(protocol_angle & 0xFF);

    // Build the command payload: [id][angle][speed_hi][speed_lo].
    std::vector<uint8_t> data;
    data.push_back(servo_id);
    const auto speed_bytes = Protocol::packUint16BE(speed);
    data.push_back(angle_byte);
    data.insert(data.end(), speed_bytes.begin(), speed_bytes.end());

    // Frame and send.
    const auto frame = Protocol::buildFrame(
        static_cast<uint8_t>(Instruction::Write), kRegServoPosition, data);
    transport_->write(frame);
}

/**
 * @brief Read the raw servo-angle bytes.
 */
std::vector<uint8_t> Driver::readServoAngle(uint8_t servo_id) {
    if (servo_id < 1 || servo_id > 18) {
        throw std::invalid_argument("Driver::readServoAngle servo_id must be between 1 and 18");
    }
    return read(kRegServoAngleRead, {servo_id});
}

/**
 * @brief Read and parse one servo angle in degrees.
 *
 * Pulls the byte for @p servo_id out of the 18-byte servo response, reinterprets
 * it as a signed 8-bit value, and maps it back to degrees.
 */
int16_t Driver::readServoAngleDeg(uint8_t servo_id) {
    const auto raw = readServoAngle(servo_id);
    if (raw.size() < 18) {
        throw ProtocolError("Driver::readServoAngleDeg expected 18 servo bytes in response");
    }

    // Select this servo's byte and reinterpret it as a signed value in [-128, 127].
    const uint8_t angle_byte = raw[static_cast<std::size_t>(servo_id - 1)];
    const int16_t protocol_angle = (angle_byte > 127)
        ? static_cast<int16_t>(angle_byte) - 256
        : static_cast<int16_t>(angle_byte);

    // Inverse of the servoMove() mapping: negatives use /128, positives use /127.
    const double angle_deg = (protocol_angle < 0)
        ? (static_cast<double>(protocol_angle) / 128.0) * 90.0
        : (static_cast<double>(protocol_angle) / 127.0) * 90.0;
    return static_cast<int16_t>(std::lround(angle_deg));
}

/**
 * @brief Read a servo's state (currently only the angle is populated).
 */
ServoState Driver::readServoState(uint8_t servo_id) {
    return ServoState {
        servo_id,
        readServoAngleDeg(servo_id),
        0,
        true,
    };
}

/**
 * @brief Send a low-level write command, retrying on failure.
 */
void Driver::write(uint8_t address, const std::vector<uint8_t>& data) {
    const auto frame = Protocol::buildFrame(static_cast<uint8_t>(Instruction::Write), address, data);
    int retries_left = options_.retry_count;
    while (true) {
        try {
            transport_->write(frame);
            return;
        } catch (const std::runtime_error& e) {
            // Exhausted all attempts: surface the failure as a TransportError.
            if (--retries_left <= 0) {
                throw TransportError(std::string("Driver::write failed after retries: ") + e.what());
            }
        }
    }
}

/**
 * @brief Send a low-level read command and return the reply's DATA section.
 *
 * Steps:
 * 1. send the Read frame,
 * 2. read the 3-byte response header (0x55, 0x00, LEN),
 * 3. read the remaining `LEN - 3` bytes,
 * 4. validate size, tail and (optionally) checksum,
 * 5. return the DATA bytes (header, LEN, INSTR, ADDR, checksum and tail stripped).
 *
 * The whole transaction is retried up to `DriverOptions::retry_count` times.
 */
std::vector<uint8_t> Driver::read(uint8_t address, const std::vector<uint8_t>& data) {
    int retries_left = options_.retry_count;
    while (true) {
        try {
            // 1. Send the read request.
            const auto frame = Protocol::buildFrame(static_cast<uint8_t>(Instruction::Read), address, data);
            transport_->write(frame);

            // 2. Read and check the fixed 3-byte header (0x55, 0x00, LEN).
            const auto header = transport_->read(3, options_.read_timeout_sec);
            if (header.size() != 3) {
                throw TimeoutError("Driver::read failed to read response header");
            }
            if (header[0] != Protocol::kHeader1 || header[1] != Protocol::kHeader2) {
                throw ValidationError("Driver::read invalid response header");
            }

            // LEN counts the whole frame; a valid frame needs at least
            // header(2) + LEN(1) + CHK(1) + tail(1) = 5 bytes.
            const uint8_t frame_len = header[2];
            if (frame_len < 5) {
                throw ValidationError("Driver::read invalid frame length");
            }

            // 3. Read the rest of the frame (LEN minus the 3 header bytes already read).
            const auto remaining = transport_->read(static_cast<std::size_t>(frame_len) - 3, options_.read_timeout_sec);
            if (remaining.size() < static_cast<std::size_t>(frame_len) - 3) {
                throw TimeoutError("Driver::read incomplete response frame");
            }

            // Reassemble the full frame from header + remaining bytes.
            std::vector<uint8_t> full_frame;
            full_frame.reserve(header.size() + remaining.size());
            full_frame.insert(full_frame.end(), header.begin(), header.end());
            full_frame.insert(full_frame.end(), remaining.begin(), remaining.end());

            // 4. Structural checks: total size, tail, and (optionally) checksum.
            if (full_frame.size() != frame_len) {
                throw ValidationError("Driver::read response size does not match LEN");
            }

            if (full_frame[full_frame.size() - 2] != Protocol::kTail1 ||
                full_frame[full_frame.size() - 1] != Protocol::kTail2) {
                throw ValidationError("Driver::read invalid response tail");
            }

            if (options_.validate_checksum && !Protocol::validateFrame(full_frame)) {
                throw ProtocolError("Driver::read invalid response checksum");
            }

            // 5. Return just the DATA section: strip header(2)+LEN+INSTR+ADDR (5 bytes)
            //    at the front and CHK+tail (3 bytes) at the back.
            return std::vector<uint8_t>(full_frame.begin() + 5, full_frame.end() - 3);
        } catch (const Error&) {
            // Library errors (Timeout/Validation/Protocol/Transport): retry, then rethrow.
            if (--retries_left <= 0) {
                throw;
            }
        } catch (const std::runtime_error& e) {
            // Unexpected transport-level errors: retry, then wrap as TransportError.
            if (--retries_left <= 0) {
                throw TransportError(std::string("Driver::read transport failure: ") + e.what());
            }
        }
    }
}

} // namespace muto_link
