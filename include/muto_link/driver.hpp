#pragma once

/**
 * @file driver.hpp
 * @brief High-level servo driver for the MUTO baseboard.
 *
 * The Driver sits on top of the Protocol and Transport layers. It turns
 * intent ("move servo 5 to +90°") into properly framed bytes, sends them
 * through the injected transport, and (for reads) parses the board's reply.
 *
 * Ownership: a Driver owns its transport via `std::unique_ptr<Transport>`.
 * When the Driver is destroyed the transport is destroyed too (and its port
 * closed) thanks to RAII.
 *
 * @see muto_link::Driver
 * @see muto_link::Sensor  (extends Driver with IMU reads)
 */

#include <cstdint>
#include <memory>
#include <vector>

#include "muto_link/export.hpp"
#include "muto_link/protocol.hpp"
#include "muto_link/transport.hpp"

namespace muto_link {

/**
 * @brief Tunable behaviour for a Driver instance.
 *
 * Passed to the Driver constructor to control timing and robustness of
 * read/write transactions. The defaults are sensible for a 115200-baud link.
 */
struct MUTO_LINK_API DriverOptions {
    /**
     * @brief Read timeout in seconds for each transport read.
     *
     * Must be > 0 (validated by the Driver constructor). Increase it if the
     * board is slow to answer or the link is noisy. Default: 0.05 s (50 ms).
     */
    double read_timeout_sec = 0.05;

    /**
     * @brief Number of attempts for a read/write transaction before giving up.
     *
     * A value of 1 means "try once, no retry". Values below 1 are clamped to 1
     * by the constructor. Default: 1.
     */
    int retry_count = 1;

    /**
     * @brief Whether to verify the checksum of received frames.
     *
     * When `true`, a reply with a bad checksum raises a ProtocolError. Set to
     * `false` only for debugging against non-conforming firmware. Default: true.
     */
    bool validate_checksum = true;
};

/**
 * @brief Snapshot of a single servo's state.
 *
 * Returned by Driver::readServoState().
 *
 * @warning Only @ref angle_deg is currently populated from the board.
 *          @ref speed and @ref torque_enabled are placeholders (0 and `true`)
 *          because the protocol read path does not report them yet.
 */
struct MUTO_LINK_API ServoState {
    uint8_t id;             ///< Servo identifier (1-18).
    int16_t angle_deg;      ///< Current angle in degrees, in the range [-90, +90].
    uint16_t speed;         ///< Reserved (always 0 for now).
    bool torque_enabled;    ///< Reserved (always `true` for now).
};

/**
 * @brief High-level driver for MUTO baseboard servo control.
 *
 * This class provides a convenient C++ interface for controlling servo motors
 * connected to the MUTO baseboard via the serial protocol. It handles frame
 * building, communication and reply parsing, and offers both low-level
 * register access and high-level servo control methods.
 *
 * The driver uses a pluggable transport layer for communication, so it works
 * with any Transport implementation (USB serial, UART, a test double, ...).
 *
 * Key features:
 * - servo torque control (enable/disable),
 * - precise servo positioning with speed control,
 * - servo angle read-back (raw bytes or parsed degrees),
 * - low-level register read/write for advanced use,
 * - automatic resource management (RAII).
 *
 * Example:
 * @code
 * auto transport = std::make_unique<UsbSerial>("/dev/ttyUSB0");
 * Driver driver(std::move(transport));
 *
 * driver.open();
 * driver.torqueOn();
 * driver.servoMove(5, 90, 1000);          // Move servo 5 to +90° at speed 1000
 * int16_t angle = driver.readServoAngleDeg(5);
 * driver.close();
 * @endcode
 */
class MUTO_LINK_API Driver {
public:
    /**
     * @brief Construct a Driver with default options.
     *
     * @param transport Transport implementation that handles the low-level
     *                  link with the MUTO baseboard. The driver takes
     *                  ownership. Must not be null.
     *
     * @throws std::invalid_argument if @p transport is null.
     */
    explicit Driver(std::unique_ptr<Transport> transport);

    /**
     * @brief Construct a Driver with explicit options.
     *
     * @param transport Transport implementation (ownership taken). Must not be
     *                  null.
     * @param options Timing/robustness options (see DriverOptions).
     *
     * @throws std::invalid_argument if @p transport is null or if
     *         `options.read_timeout_sec <= 0`.
     */
    explicit Driver(std::unique_ptr<Transport> transport, DriverOptions options);

    /**
     * @brief Destroy the Driver.
     *
     * The owned transport is destroyed here, which closes the connection if it
     * was still open. Virtual so that Sensor can extend Driver safely.
     */
    virtual ~Driver() = default;

    /**
     * @brief Open the transport connection.
     *
     * Establishes communication with the MUTO baseboard. Must be called before
     * any servo control operation.
     *
     * @throws std::runtime_error if the connection cannot be established.
     */
    void open();

    /**
     * @brief Close the transport connection.
     *
     * Terminates communication with the baseboard. Called automatically on
     * destruction, but you may call it explicitly to release the port early.
     */
    void close();

    /**
     * @brief Enable torque on all servos.
     *
     * Once torque is on, the servos actively hold their positions and respond
     * to movement commands. Call this before servoMove().
     *
     * @throws std::runtime_error (TransportError) if the command fails to send.
     */
    void torqueOn();

    /**
     * @brief Disable torque on all servos.
     *
     * With torque off, the servos can be back-driven by hand and ignore
     * movement commands until torque is re-enabled.
     *
     * @throws std::runtime_error (TransportError) if the command fails to send.
     */
    void torqueOff();

    /**
     * @brief Move a servo to a target angle at a given speed.
     *
     * Commands servo @p servo_id to move to @p angle_deg using movement speed
     * @p speed. Torque must be enabled (torqueOn()) for the servo to actually
     * move.
     *
     * @param servo_id Servo to move (1-18).
     * @param angle_deg Target angle in degrees. Values outside [-90, +90] are
     *                  clamped to that range before being converted to the
     *                  protocol's signed 8-bit representation.
     * @param speed Movement speed (0-65535). Note the firmware convention:
     *              `0` = maximum speed, `65535` = minimum speed.
     *
     * @throws std::invalid_argument if @p servo_id is not in [1, 18].
     * @throws std::runtime_error (TransportError) if the command fails to send.
     */
    void servoMove(uint8_t servo_id, int16_t angle_deg, uint16_t speed);

    /**
     * @brief Read the raw servo-angle bytes from the board.
     *
     * Queries the baseboard for servo positions. The protocol returns one byte
     * per servo (18 bytes total), even when a single @p servo_id is requested.
     * Use readServoAngleDeg() to obtain a parsed angle for one servo.
     *
     * @param servo_id Servo to read (1-18). Used to address the request.
     * @return Raw servo-angle bytes; index 0 corresponds to servo 1.
     *
     * @throws std::invalid_argument if @p servo_id is not in [1, 18].
     * @throws std::runtime_error if the read transaction fails.
     */
    std::vector<uint8_t> readServoAngle(uint8_t servo_id);

    /**
     * @brief Read and parse one servo angle in degrees.
     *
     * Extracts the byte for @p servo_id from the 18-byte servo response and
     * converts it from the protocol's signed 8-bit domain back to degrees in
     * the range [-90, +90].
     *
     * @param servo_id Servo to read (1-18).
     * @return The servo angle in degrees (rounded to the nearest integer).
     *
     * @throws std::invalid_argument if @p servo_id is not in [1, 18].
     * @throws ProtocolError if the response does not contain 18 servo bytes.
     * @throws std::runtime_error if the read transaction fails.
     */
    int16_t readServoAngleDeg(uint8_t servo_id);

    /**
     * @brief Read a servo's state as a ServoState snapshot.
     *
     * Convenience wrapper around readServoAngleDeg().
     *
     * @param servo_id Servo to read (1-18).
     * @return A ServoState. Only ServoState::angle_deg reflects the board;
     *         ServoState::speed and ServoState::torque_enabled are placeholders.
     *
     * @throws std::invalid_argument if @p servo_id is not in [1, 18].
     * @throws std::runtime_error if the read transaction fails.
     */
    ServoState readServoState(uint8_t servo_id);

    /**
     * @brief Send a low-level write command to the baseboard.
     *
     * Builds a Write frame for @p address carrying @p data and sends it,
     * retrying up to `DriverOptions::retry_count` times on failure. This is an
     * escape hatch for advanced users who need direct register access.
     *
     * @param address Register address to write to (0-255).
     * @param data Data bytes to write.
     *
     * @throws std::runtime_error (TransportError) if the write fails after all
     *         retries.
     */
    void write(uint8_t address, const std::vector<uint8_t>& data);

    /**
     * @brief Send a low-level read command and return the parsed payload.
     *
     * Sends a Read frame for @p address, then reads and validates the reply
     * frame and returns just its DATA section (header, LEN, INSTR, ADDR,
     * checksum and tail are stripped). Retries up to
     * `DriverOptions::retry_count` times on failure.
     *
     * @param address Register address to read from (0-255).
     * @param data Command data specifying what to read.
     * @return The DATA bytes of the board's reply frame.
     *
     * @throws TimeoutError if the reply does not arrive in time.
     * @throws ValidationError / ProtocolError if the reply is malformed or its
     *         checksum is wrong.
     * @throws std::runtime_error (TransportError) on transport failure.
     */
    std::vector<uint8_t> read(uint8_t address, const std::vector<uint8_t>& data);

protected:
    /** @brief Transport used to communicate with the baseboard. */
    std::unique_ptr<Transport> transport_;

    /** @brief Active timing/robustness options. */
    DriverOptions options_;

private:
    /** @brief Register address for the "torque on" command. */
    static constexpr uint8_t kRegTorque = 0x26;

    /** @brief Register address for servo position commands. */
    static constexpr uint8_t kRegServoPosition = 0x40;

    /** @brief Register address for the "torque off" command. */
    static constexpr uint8_t kRegTorqueOff = 0x27;

    /** @brief Register address for reading servo angles. */
    static constexpr uint8_t kRegServoAngleRead = 0x50;
};

} // namespace muto_link
