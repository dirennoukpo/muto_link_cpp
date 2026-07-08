#pragma once

/**
 * @file protocol.hpp
 * @brief MUTO wire-protocol definitions: frame layout, checksum and byte
 *        (de)serialization helpers.
 *
 * This header describes how bytes on the serial link are grouped into
 * *frames*. Everything here is stateless: `Protocol` is a namespace-like class
 * of `static` helpers used by the Driver/Sensor layers to build outgoing
 * frames and validate incoming ones.
 *
 * For the complete, language-agnostic specification (with worked numeric
 * examples), see the Protocol reference guide, docs/protocol.md.
 *
 * @see muto_link::Protocol
 */

#include <cstdint>
#include <vector>

#include "muto_link/export.hpp"

namespace muto_link {

/**
 * @brief Instruction (command) types understood by the MUTO baseboard.
 *
 * The first payload byte after LEN tells the board what kind of transaction
 * this frame is:
 * - `Write` (0x01): push data to a register on the board,
 * - `Read`  (0x02): request data from a register,
 * - `Reply` (0x12): the board's answer to a `Read`.
 */
enum class Instruction : uint8_t {
    Write = 0x01,   ///< Write instruction (host -> board).
    Read  = 0x02,   ///< Read instruction (host -> board).
    Reply = 0x12,   ///< Reply frame (board -> host).
};

/**
 * @brief Stateless helpers for the MUTO communication protocol.
 *
 * This class gathers everything related to talking to the MUTO-rs baseboard on
 * the wire. It defines the framing constants and provides the utilities to:
 * - build outgoing frames (buildFrame()),
 * - compute and verify checksums (checksum()),
 * - validate received frames (validateFrame()),
 * - convert between the frame's big-endian byte order and C++ integers
 *   (packUint16BE() / unpackUint16BE()).
 *
 * Frame format:
 * @code
 * [0x55][0x00]  [LEN]  [INSTR]  [ADDR]  [DATA...]  [CHK]  [0x00][0xAA]
 *  HEADER        \_________ PAYLOAD (LEN counts the whole frame) _/  TAIL
 * @endcode
 *
 * Where:
 * - `0x55 0x00` = frame header,
 * - `LEN`       = total frame length in bytes (`data.size() + 8`),
 * - `INSTR`     = instruction type (Write/Read/Reply),
 * - `ADDR`      = target register address,
 * - `DATA`      = payload data (0 .. ::kMaxData bytes),
 * - `CHK`       = checksum over [LEN, INSTR, ADDR, DATA...],
 * - `0x00 0xAA` = frame tail.
 *
 * @note All methods are `static`; `Protocol` is never instantiated.
 */
class MUTO_LINK_API Protocol {
public:
    static constexpr uint8_t kHeader1 = 0x55;      ///< First header byte.
    static constexpr uint8_t kHeader2 = 0x00;      ///< Second header byte.
    static constexpr uint8_t kTail1   = 0x00;      ///< First tail byte.
    static constexpr uint8_t kTail2   = 0xAA;      ///< Second tail byte.
    static constexpr std::size_t kMaxData = 250;   ///< Maximum DATA bytes per frame.

    /**
     * @brief Build a complete, valid protocol frame.
     *
     * Assembles a well-formed frame including header, LEN, instruction,
     * register address, data, checksum and tail.
     *
     * @param instruction Instruction byte. Must be one of Instruction::Write,
     *                    Instruction::Read or Instruction::Reply.
     * @param address Target register address (0-255).
     * @param data Payload bytes (at most ::kMaxData).
     *
     * @return A byte vector forming a complete, self-consistent frame.
     *
     * @throws std::invalid_argument if @p instruction is not a valid
     *         Instruction, or if @p data exceeds ::kMaxData bytes.
     */
    static std::vector<uint8_t> buildFrame(uint8_t instruction, uint8_t address, const std::vector<uint8_t>& data);

    /**
     * @brief Compute the checksum over a frame payload.
     *
     * Algorithm: `CHK = 255 - (sum(payload) % 256)`, where @p payload is the
     * run of bytes `[LEN, INSTR, ADDR, DATA...]` (i.e. everything between the
     * header and the checksum byte).
     *
     * @param payload Payload bytes, excluding header, checksum and tail.
     * @return The checksum byte.
     */
    static uint8_t checksum(const std::vector<uint8_t>& payload);

    /**
     * @brief Validate that a received frame is well-formed.
     *
     * Checks, in order:
     * - the frame is at least 7 bytes long,
     * - the header and tail bytes are correct,
     * - the declared LEN matches the actual frame length,
     * - the checksum matches.
     *
     * @param frame The complete frame to validate.
     * @return `true` if the frame is valid, `false` otherwise.
     */
    static bool validateFrame(const std::vector<uint8_t>& frame);

    /**
     * @brief Encode a 16-bit value as big-endian (network byte order).
     *
     * @param value The 16-bit value to encode.
     * @return A 2-byte vector `[MSB, LSB]`.
     */
    static std::vector<uint8_t> packUint16BE(uint16_t value);

    /**
     * @brief Decode a 16-bit value from big-endian bytes.
     *
     * @param bytes A vector holding at least 2 big-endian bytes `[MSB, LSB]`.
     * @return The decoded 16-bit value.
     *
     * @throws std::invalid_argument if @p bytes contains fewer than 2 bytes.
     */
    static uint16_t unpackUint16BE(const std::vector<uint8_t>& bytes);
};

} // namespace muto_link
