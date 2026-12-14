#pragma once

#include <array>
#include <bit>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <expected>
#include <limits>
#include <span>
#include <string_view>

namespace custom_arm_protocol {

static_assert(sizeof(float) == 4 && std::numeric_limits<float>::is_iec559,
              "IEEE-754 32-bit float is required by wire format");

inline constexpr std::array<std::byte, 2> kMagic{std::byte{'O'}, std::byte{'W'}};   // 这两个字母代表什么意思呢，总之一定不是守望先锋（逃
inline constexpr std::uint8_t kProtocolVersion = 1;

inline constexpr std::size_t kHeaderSize = 8;
inline constexpr std::size_t kCrcSize = 2;
inline constexpr std::size_t kMinFrameSize = kHeaderSize + kCrcSize;

inline constexpr std::size_t kUplinkMaxPayloadBytes = 60;
inline constexpr std::size_t kDownlinkMaxPayloadBytes = 300;

inline constexpr std::size_t kNumJoints = 7;
inline constexpr std::size_t kUplinkBodySize = 32;
inline constexpr std::size_t kUplinkFrameSize = kHeaderSize + kUplinkBodySize + kCrcSize;

static_assert(kUplinkFrameSize == 42);
static_assert(kUplinkFrameSize <= kUplinkMaxPayloadBytes);

enum class MsgType : std::uint8_t {
    kUplinkArmCommand = 0x01,
    kDownlinkArmState = 0x02,
};

enum class ControlMode : std::uint8_t {
    kIdle = 0,
    kJointSync = 1,
};

enum class Error : std::uint8_t {
    kBufferTooSmall,
    kNonFiniteValue,
    kFrameTooShort,
    kBadMagic,
    kUnsupportedVersion,
    kLengthMismatch,
    kBadCrc,
    kUnknownMsgType,
    kInvalidBodyLength,
    kInvalidMode,
};

constexpr std::string_view to_string(Error err) noexcept {
    switch (err) {
    case Error::kBufferTooSmall: return "buffer too small";
    case Error::kNonFiniteValue: return "non-finite floating-point value";
    case Error::kFrameTooShort: return "frame shorter than minimum size";
    case Error::kBadMagic: return "invalid magic bytes";
    case Error::kUnsupportedVersion: return "unsupported protocol version";
    case Error::kLengthMismatch: return "frame length does not match body_len";
    case Error::kBadCrc: return "CRC-16 verification failed";
    case Error::kUnknownMsgType: return "unknown or unexpected message type";
    case Error::kInvalidBodyLength: return "invalid body length for message type";
    case Error::kInvalidMode: return "invalid control mode";
    }
    return "unknown error";
}

namespace flags {

inline constexpr std::uint16_t kEnable = 1u << 0;
inline constexpr std::uint16_t kEstop = 1u << 1;
inline constexpr std::uint16_t kGripperClosed = 1u << 2;

} // namespace flags

struct FrameHeader {
    std::uint8_t version{kProtocolVersion};
    MsgType msg_type{MsgType::kUplinkArmCommand};
    std::uint16_t seq{0};
    std::uint16_t body_len{0};

    friend constexpr bool operator==(const FrameHeader&, const FrameHeader&) = default;
};

struct FrameEnvelope {
    FrameHeader header{};
    std::span<const std::byte> body{};
};

struct UplinkArmCommand {
    ControlMode mode{ControlMode::kIdle};
    std::uint16_t flags{0};
    std::array<float, kNumJoints> joint_angles{};

    [[nodiscard]] constexpr bool enable() const noexcept {
        return (flags & flags::kEnable) != 0;
    }

    [[nodiscard]] constexpr bool estop() const noexcept {
        return (flags & flags::kEstop) != 0;
    }

    [[nodiscard]] constexpr bool gripper_closed() const noexcept {
        return (flags & flags::kGripperClosed) != 0;
    }

    constexpr void set_enable(bool value) noexcept { set_flag(flags::kEnable, value); }
    constexpr void set_estop(bool value) noexcept { set_flag(flags::kEstop, value); }
    constexpr void set_gripper_closed(bool value) noexcept {
        set_flag(flags::kGripperClosed, value);
    }

    friend constexpr bool operator==(const UplinkArmCommand&, const UplinkArmCommand&) = default;

private:
    constexpr void set_flag(std::uint16_t mask, bool value) noexcept {
        if (value) {
            flags |= mask;
        } else {
            flags &= static_cast<std::uint16_t>(~mask);
        }
    }
};

struct DecodedUplinkFrame {
    FrameHeader header{};
    UplinkArmCommand command{};

    friend constexpr bool operator==(const DecodedUplinkFrame&, const DecodedUplinkFrame&) = default;
};

/// @brief Compute CRC-16/CCITT-FALSE (poly=0x1021, init=0xFFFF, xorout=0x0000).
[[nodiscard]] constexpr std::uint16_t crc16_ccitt(std::span<const std::byte> data) noexcept {
    std::uint16_t crc = 0xFFFFu;
    for (const std::byte b : data) {
        crc ^= static_cast<std::uint16_t>(std::to_integer<std::uint8_t>(b)) << 8u;
        for (int bit = 0; bit < 8; ++bit) {
            if ((crc & 0x8000u) != 0u) {
                crc = static_cast<std::uint16_t>((crc << 1u) ^ 0x1021u);
            } else {
                crc = static_cast<std::uint16_t>(crc << 1u);
            }
        }
    }
    return crc;
}

namespace detail {

class ByteWriter {
public:
    explicit constexpr ByteWriter(std::span<std::byte> buf) noexcept
        : buf_(buf) {}

    [[nodiscard]] constexpr bool write_u8(std::uint8_t v) noexcept {
        if (pos_ + 1 > buf_.size()) {
            return false;
        }
        buf_[pos_++] = static_cast<std::byte>(v);
        return true;
    }

    [[nodiscard]] constexpr bool write_u16_le(std::uint16_t v) noexcept {
        if (pos_ + 2 > buf_.size()) {
            return false;
        }
        buf_[pos_++] = static_cast<std::byte>(v & 0xFFu);
        buf_[pos_++] = static_cast<std::byte>((v >> 8u) & 0xFFu);
        return true;
    }

    [[nodiscard]] constexpr bool write_f32_le(float v) noexcept {
        if (pos_ + 4 > buf_.size()) {
            return false;
        }
        const auto bits = std::bit_cast<std::uint32_t>(v);
        buf_[pos_++] = static_cast<std::byte>(bits & 0xFFu);
        buf_[pos_++] = static_cast<std::byte>((bits >> 8u) & 0xFFu);
        buf_[pos_++] = static_cast<std::byte>((bits >> 16u) & 0xFFu);
        buf_[pos_++] = static_cast<std::byte>((bits >> 24u) & 0xFFu);
        return true;
    }

    [[nodiscard]] constexpr std::size_t written() const noexcept { return pos_; }

private:
    std::span<std::byte> buf_;
    std::size_t pos_{0};
};

class ByteReader {
public:
    explicit constexpr ByteReader(std::span<const std::byte> buf) noexcept
        : buf_(buf) {}

    [[nodiscard]] constexpr std::expected<std::uint8_t, Error> read_u8() noexcept {
        if (pos_ + 1 > buf_.size()) {
            return std::unexpected(Error::kLengthMismatch);
        }
        return std::to_integer<std::uint8_t>(buf_[pos_++]);
    }

    [[nodiscard]] constexpr std::expected<std::uint16_t, Error> read_u16_le() noexcept {
        if (pos_ + 2 > buf_.size()) {
            return std::unexpected(Error::kLengthMismatch);
        }
        const auto b0 = static_cast<std::uint16_t>(std::to_integer<std::uint8_t>(buf_[pos_++]));
        const auto b1 = static_cast<std::uint16_t>(std::to_integer<std::uint8_t>(buf_[pos_++]));
        return static_cast<std::uint16_t>(b0 | (b1 << 8u));
    }

    [[nodiscard]] constexpr std::expected<float, Error> read_f32_le() noexcept {
        if (pos_ + 4 > buf_.size()) {
            return std::unexpected(Error::kLengthMismatch);
        }
        const auto b0 = static_cast<std::uint32_t>(std::to_integer<std::uint8_t>(buf_[pos_++]));
        const auto b1 = static_cast<std::uint32_t>(std::to_integer<std::uint8_t>(buf_[pos_++]));
        const auto b2 = static_cast<std::uint32_t>(std::to_integer<std::uint8_t>(buf_[pos_++]));
        const auto b3 = static_cast<std::uint32_t>(std::to_integer<std::uint8_t>(buf_[pos_++]));
        const std::uint32_t bits = b0 | (b1 << 8u) | (b2 << 16u) | (b3 << 24u);
        return std::bit_cast<float>(bits);
    }

    [[nodiscard]] constexpr std::size_t remaining() const noexcept { return buf_.size() - pos_; }

private:
    std::span<const std::byte> buf_;
    std::size_t pos_{0};
};

[[nodiscard]] constexpr bool is_valid_msg_type(std::uint8_t raw) noexcept {
    return raw == static_cast<std::uint8_t>(MsgType::kUplinkArmCommand)
        || raw == static_cast<std::uint8_t>(MsgType::kDownlinkArmState);
}

[[nodiscard]] constexpr bool is_valid_control_mode(std::uint8_t raw) noexcept {
    return raw == static_cast<std::uint8_t>(ControlMode::kIdle)
        || raw == static_cast<std::uint8_t>(ControlMode::kJointSync);
}

} // namespace detail

/// @brief Encode a complete protocol frame (8B header + body + 2B CRC-16).
/// Reused by both uplink and future downlink message codecs.
template <typename BodyWriter>
[[nodiscard]] inline std::expected<std::size_t, Error> encode_frame_envelope(
    MsgType msg_type, std::uint16_t seq, std::uint16_t body_len, BodyWriter&& write_body,
    std::span<std::byte> out) noexcept {
    const std::size_t total_size = kHeaderSize + static_cast<std::size_t>(body_len) + kCrcSize;
    if (out.size() < total_size) {
        return std::unexpected(Error::kBufferTooSmall);
    }

    detail::ByteWriter header_writer(out.first(kHeaderSize));
    if (!header_writer.write_u8(std::to_integer<std::uint8_t>(kMagic[0]))
        || !header_writer.write_u8(std::to_integer<std::uint8_t>(kMagic[1]))
        || !header_writer.write_u8(kProtocolVersion)
        || !header_writer.write_u8(static_cast<std::uint8_t>(msg_type))
        || !header_writer.write_u16_le(seq) || !header_writer.write_u16_le(body_len)) {
        return std::unexpected(Error::kBufferTooSmall);
    }

    detail::ByteWriter body_writer(out.subspan(kHeaderSize, body_len));
    if (!write_body(body_writer) || body_writer.written() != body_len) {
        return std::unexpected(Error::kInvalidBodyLength);
    }

    const std::size_t crc_offset = kHeaderSize + static_cast<std::size_t>(body_len);
    const std::uint16_t crc = crc16_ccitt(out.first(crc_offset));
    detail::ByteWriter crc_writer(out.subspan(crc_offset, kCrcSize));
    if (!crc_writer.write_u16_le(crc)) {
        return std::unexpected(Error::kBufferTooSmall);
    }

    return total_size;
}

/// @brief Validate and unwrap a raw protocol frame into header + body span.
[[nodiscard]] inline std::expected<FrameEnvelope, Error> decode_frame_envelope(
    std::span<const std::byte> frame) noexcept {
    if (frame.size() < kMinFrameSize) {
        return std::unexpected(Error::kFrameTooShort);
    }
    if (frame[0] != kMagic[0] || frame[1] != kMagic[1]) {
        return std::unexpected(Error::kBadMagic);
    }

    detail::ByteReader reader(frame.subspan(kMagic.size(), kHeaderSize - kMagic.size()));

    const auto version = reader.read_u8();
    if (!version) {
        return std::unexpected(version.error());
    }
    if (*version != kProtocolVersion) {
        return std::unexpected(Error::kUnsupportedVersion);
    }

    const auto raw_msg_type = reader.read_u8();
    const auto seq = reader.read_u16_le();
    const auto body_len = reader.read_u16_le();
    if (!raw_msg_type || !seq || !body_len) {
        return std::unexpected(Error::kLengthMismatch);
    }

    const std::size_t expected_size =
        kHeaderSize + static_cast<std::size_t>(*body_len) + kCrcSize;
    if (frame.size() != expected_size) {
        return std::unexpected(Error::kLengthMismatch);
    }

    const std::size_t crc_offset = kHeaderSize + static_cast<std::size_t>(*body_len);
    const std::uint16_t computed_crc = crc16_ccitt(frame.first(crc_offset));
    detail::ByteReader crc_reader(frame.subspan(crc_offset, kCrcSize));
    const auto wire_crc = crc_reader.read_u16_le();
    if (!wire_crc) {
        return std::unexpected(wire_crc.error());
    }
    if (computed_crc != *wire_crc) {
        return std::unexpected(Error::kBadCrc);
    }

    if (!detail::is_valid_msg_type(*raw_msg_type)) {
        return std::unexpected(Error::kUnknownMsgType);
    }

    return FrameEnvelope{
        .header = FrameHeader{
            .version = *version,
            .msg_type = static_cast<MsgType>(*raw_msg_type),
            .seq = *seq,
            .body_len = *body_len,
        },
        .body = frame.subspan(kHeaderSize, *body_len),
    };
}

/// @brief Encode a v1 7-DOF uplink arm command (42 bytes total, <= 60B limit).
[[nodiscard]] inline std::expected<std::size_t, Error> encode_uplink(
    const UplinkArmCommand& cmd, std::uint16_t seq, std::span<std::byte> out) noexcept {
    if (!detail::is_valid_control_mode(static_cast<std::uint8_t>(cmd.mode))) {
        return std::unexpected(Error::kInvalidMode);
    }
    for (const float angle : cmd.joint_angles) {
        if (!std::isfinite(angle)) {
            return std::unexpected(Error::kNonFiniteValue);
        }
    }

    return encode_frame_envelope(
        MsgType::kUplinkArmCommand, seq, static_cast<std::uint16_t>(kUplinkBodySize),
        [&cmd](detail::ByteWriter& writer) noexcept -> bool {
            if (!writer.write_u8(static_cast<std::uint8_t>(cmd.mode)) || !writer.write_u8(0)
                || !writer.write_u16_le(cmd.flags)) {
                return false;
            }
            for (const float angle : cmd.joint_angles) {
                if (!writer.write_f32_le(angle)) {
                    return false;
                }
            }
            return true;
        },
        out);
}

/// @brief Decode and validate a v1 7-DOF uplink arm command frame.
[[nodiscard]] inline std::expected<DecodedUplinkFrame, Error> decode_uplink(
    std::span<const std::byte> frame) noexcept {
    const auto envelope = decode_frame_envelope(frame);
    if (!envelope) {
        return std::unexpected(envelope.error());
    }
    if (envelope->header.msg_type != MsgType::kUplinkArmCommand) {
        return std::unexpected(Error::kUnknownMsgType);
    }
    if (envelope->body.size() != kUplinkBodySize) {
        return std::unexpected(Error::kInvalidBodyLength);
    }

    detail::ByteReader reader(envelope->body);
    const auto raw_mode = reader.read_u8();
    const auto reserved = reader.read_u8();
    const auto wire_flags = reader.read_u16_le();
    if (!raw_mode || !reserved || !wire_flags) {
        return std::unexpected(Error::kLengthMismatch);
    }
    if (!detail::is_valid_control_mode(*raw_mode)) {
        return std::unexpected(Error::kInvalidMode);
    }

    UplinkArmCommand cmd{};
    cmd.mode = static_cast<ControlMode>(*raw_mode);
    cmd.flags = *wire_flags;

    for (std::size_t i = 0; i < kNumJoints; ++i) {
        const auto angle = reader.read_f32_le();
        if (!angle) {
            return std::unexpected(angle.error());
        }
        if (!std::isfinite(*angle)) {
            return std::unexpected(Error::kNonFiniteValue);
        }
        cmd.joint_angles[i] = *angle;
    }

    return DecodedUplinkFrame{
        .header = envelope->header,
        .command = cmd,
    };
}

} // namespace custom_arm_protocol
