#pragma once

/**
 * @file errors.hpp
 * @brief Typed exception hierarchy used across the library.
 *
 * Every library-specific exception derives from muto_link::Error, which itself
 * derives from `std::runtime_error`. This lets callers catch at the precision
 * they want:
 *
 * @code
 * try {
 *     auto angle = driver.readServoAngleDeg(5);
 * } catch (const muto_link::TimeoutError& e) {
 *     // the board did not answer in time
 * } catch (const muto_link::ProtocolError& e) {
 *     // a reply arrived but was malformed / had a bad checksum
 * } catch (const muto_link::Error& e) {
 *     // any other library error
 * } catch (const std::exception& e) {
 *     // e.g. std::invalid_argument for a bad servo id
 * }
 * @endcode
 *
 * Hierarchy:
 * @code
 * std::runtime_error
 *   └── Error
 *         ├── TransportError
 *         │     └── TimeoutError
 *         └── ProtocolError
 *               └── ValidationError
 * @endcode
 *
 * @note Argument-validation failures (e.g. an out-of-range servo id) are
 *       reported with `std::invalid_argument`, which is *not* part of this
 *       hierarchy; catch `std::exception` to cover both.
 */

#include <stdexcept>
#include <string>

#include "muto_link/export.hpp"

namespace muto_link {

/**
 * @brief Base class for all library-specific exceptions.
 */
class MUTO_LINK_API Error : public std::runtime_error {
public:
    /** @brief Construct with a human-readable message. */
    explicit Error(const std::string& message) : std::runtime_error(message) {}
};

/**
 * @brief Failure in the transport layer (port closed, I/O error, ...).
 */
class MUTO_LINK_API TransportError : public Error {
public:
    /** @brief Construct with a human-readable message. */
    explicit TransportError(const std::string& message) : Error(message) {}
};

/**
 * @brief Failure in the protocol layer (malformed or inconsistent frame).
 */
class MUTO_LINK_API ProtocolError : public Error {
public:
    /** @brief Construct with a human-readable message. */
    explicit ProtocolError(const std::string& message) : Error(message) {}
};

/**
 * @brief A transport operation timed out (expected bytes did not arrive).
 */
class MUTO_LINK_API TimeoutError : public TransportError {
public:
    /** @brief Construct with a human-readable message. */
    explicit TimeoutError(const std::string& message) : TransportError(message) {}
};

/**
 * @brief A received frame failed validation (bad header/tail/length/checksum).
 */
class MUTO_LINK_API ValidationError : public ProtocolError {
public:
    /** @brief Construct with a human-readable message. */
    explicit ValidationError(const std::string& message) : ProtocolError(message) {}
};

} // namespace muto_link
