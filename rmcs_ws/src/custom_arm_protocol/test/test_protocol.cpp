#include <custom_arm_protocol/protocol.hpp>

#include <gtest/gtest.h>

#include <array>
#include <bit>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <span>
#include <string_view>

namespace {

using namespace custom_arm_protocol;

constexpr std::byte b(std::uint8_t v) noexcept {
    return static_cast<std::byte>(v);
}

std::uint8_t u8(std::byte v) noexcept {
    return std::to_integer<std::uint8_t>(v);
}

std::uint16_t u16_le(std::span<const std::byte> s, std::size_t offset) noexcept {
    return static_cast<std::uint16_t>(u8(s[offset]) | (static_cast<std::uint16_t>(u8(s[offset + 1])) << 8u));
}

float f32_le(std::span<const std::byte> s, std::size_t offset) noexcept {
    const std::uint32_t bits = static_cast<std::uint32_t>(u8(s[offset]))
                             | (static_cast<std::uint32_t>(u8(s[offset + 1])) << 8u)
                             | (static_cast<std::uint32_t>(u8(s[offset + 2])) << 16u)
                             | (static_cast<std::uint32_t>(u8(s[offset + 3])) << 24u);
    return std::bit_cast<float>(bits);
}

void write_u16_le(std::span<std::byte> s, std::size_t offset, std::uint16_t v) noexcept {
    s[offset] = b(static_cast<std::uint8_t>(v & 0xFFu));
    s[offset + 1] = b(static_cast<std::uint8_t>((v >> 8u) & 0xFFu));
}

void recompute_crc(std::span<std::byte> frame) noexcept {
    const std::size_t crc_offset = frame.size() - kCrcSize;
    const auto crc = crc16_ccitt(frame.first(crc_offset));
    write_u16_le(frame, crc_offset, crc);
}

TEST(CustomArmProtocolTest, Crc16StandardVector) {
    constexpr std::string_view kInput = "123456789";
    const auto bytes = std::as_bytes(std::span{kInput});
    EXPECT_EQ(crc16_ccitt(bytes), 0x29B1u);
}

TEST(CustomArmProtocolTest, UplinkRoundTrip) {
    UplinkArmCommand cmd{};
    cmd.mode = ControlMode::kJointSync;
    cmd.set_enable(true);
    cmd.set_estop(false);
    cmd.set_gripper_closed(true);
    cmd.joint_angles = {0.0f, -1.25f, 0.5f, 3.141592f, -0.001f, 2.75f, -2.5f};

    std::array<std::byte, kUplinkMaxPayloadBytes> buf{};
    const auto encoded_len = encode_uplink(cmd, 0x1234u, buf);
    ASSERT_TRUE(encoded_len.has_value());
    EXPECT_EQ(*encoded_len, kUplinkFrameSize);

    const auto decoded = decode_uplink(std::span{buf}.first(*encoded_len));
    ASSERT_TRUE(decoded.has_value());
    EXPECT_EQ(decoded->header.version, kProtocolVersion);
    EXPECT_EQ(decoded->header.msg_type, MsgType::kUplinkArmCommand);
    EXPECT_EQ(decoded->header.seq, 0x1234u);
    EXPECT_EQ(decoded->header.body_len, kUplinkBodySize);
    EXPECT_EQ(decoded->command, cmd);
    EXPECT_TRUE(decoded->command.enable());
    EXPECT_FALSE(decoded->command.estop());
    EXPECT_TRUE(decoded->command.gripper_closed());
}

TEST(CustomArmProtocolTest, GoldenWireLayout) {
    UplinkArmCommand cmd{};
    cmd.mode = ControlMode::kJointSync;
    cmd.set_enable(true);
    cmd.set_estop(true);
    cmd.set_gripper_closed(false);
    cmd.joint_angles = {1.0f, -2.0f, 0.25f, -0.5f, 1.5f, -3.0f, 0.125f};

    std::array<std::byte, kUplinkFrameSize> buf{};
    const auto len = encode_uplink(cmd, 0xBEEFu, buf);
    ASSERT_TRUE(len.has_value());
    ASSERT_EQ(*len, 42u);

    EXPECT_EQ(buf[0], b('O'));
    EXPECT_EQ(buf[1], b('W'));
    EXPECT_EQ(u8(buf[2]), 1u);
    EXPECT_EQ(u8(buf[3]), 0x01u);
    EXPECT_EQ(u16_le(buf, 4), 0xBEEFu);
    EXPECT_EQ(u16_le(buf, 6), 32u);
    EXPECT_EQ(u8(buf[8]), static_cast<std::uint8_t>(ControlMode::kJointSync));
    EXPECT_EQ(u8(buf[9]), 0u);
    EXPECT_EQ(u16_le(buf, 10), flags::kEnable | flags::kEstop);

    for (std::size_t i = 0; i < kNumJoints; ++i) {
        EXPECT_FLOAT_EQ(f32_le(buf, 12 + i * 4), cmd.joint_angles[i]);
    }

    const std::uint16_t expected_crc = crc16_ccitt(std::span{buf}.first(40));
    EXPECT_EQ(u16_le(buf, 40), expected_crc);
}

TEST(CustomArmProtocolTest, BufferTooSmall) {
    UplinkArmCommand cmd{};
    std::array<std::byte, kUplinkFrameSize - 1> too_small{};
    const auto res = encode_uplink(cmd, 1u, too_small);
    ASSERT_FALSE(res.has_value());
    EXPECT_EQ(res.error(), Error::kBufferTooSmall);
}

TEST(CustomArmProtocolTest, EncodeRejectsNonFiniteAndInvalidMode) {
    std::array<std::byte, kUplinkMaxPayloadBytes> buf{};

    {
        UplinkArmCommand cmd{};
        cmd.joint_angles[3] = std::numeric_limits<float>::quiet_NaN();
        const auto res = encode_uplink(cmd, 1u, buf);
        ASSERT_FALSE(res.has_value());
        EXPECT_EQ(res.error(), Error::kNonFiniteValue);
    }
    {
        UplinkArmCommand cmd{};
        cmd.joint_angles[0] = std::numeric_limits<float>::infinity();
        const auto res = encode_uplink(cmd, 1u, buf);
        ASSERT_FALSE(res.has_value());
        EXPECT_EQ(res.error(), Error::kNonFiniteValue);
    }
    {
        UplinkArmCommand cmd{};
        cmd.joint_angles[6] = -std::numeric_limits<float>::infinity();
        const auto res = encode_uplink(cmd, 1u, buf);
        ASSERT_FALSE(res.has_value());
        EXPECT_EQ(res.error(), Error::kNonFiniteValue);
    }
    {
        UplinkArmCommand cmd{};
        cmd.mode = static_cast<ControlMode>(99);
        const auto res = encode_uplink(cmd, 1u, buf);
        ASSERT_FALSE(res.has_value());
        EXPECT_EQ(res.error(), Error::kInvalidMode);
    }
}

TEST(CustomArmProtocolTest, DecodeErrorCases) {
    UplinkArmCommand cmd{};
    cmd.mode = ControlMode::kJointSync;
    cmd.set_enable(true);
    std::array<std::byte, kUplinkFrameSize> valid{};
    ASSERT_TRUE(encode_uplink(cmd, 7u, valid).has_value());

    // Frame too short
    for (std::size_t len = 0; len < kMinFrameSize; ++len) {
        const auto res = decode_uplink(std::span{valid}.first(len));
        ASSERT_FALSE(res.has_value());
        EXPECT_EQ(res.error(), Error::kFrameTooShort);
    }

    // Bad magic
    {
        auto bad = valid;
        bad[0] = b('X');
        const auto res = decode_uplink(bad);
        ASSERT_FALSE(res.has_value());
        EXPECT_EQ(res.error(), Error::kBadMagic);
    }

    // Unsupported version
    {
        auto bad = valid;
        bad[2] = b(2);
        const auto res = decode_uplink(bad);
        ASSERT_FALSE(res.has_value());
        EXPECT_EQ(res.error(), Error::kUnsupportedVersion);
    }

    // Length mismatch: truncated body and extra trailing byte
    {
        const auto res = decode_uplink(std::span{valid}.first(kUplinkFrameSize - 1));
        ASSERT_FALSE(res.has_value());
        EXPECT_EQ(res.error(), Error::kLengthMismatch);

        std::array<std::byte, kUplinkFrameSize + 1> extended{};
        std::copy(valid.begin(), valid.end(), extended.begin());
        const auto res2 = decode_uplink(extended);
        ASSERT_FALSE(res2.has_value());
        EXPECT_EQ(res2.error(), Error::kLengthMismatch);
    }

    // Single-bit flips in header, body, and CRC -> kBadCrc
    for (const std::size_t idx : {std::size_t{3}, std::size_t{5}, std::size_t{15}, std::size_t{40}}) {
        auto corrupted = valid;
        corrupted[idx] ^= b(0x01);
        const auto res = decode_uplink(corrupted);
        ASSERT_FALSE(res.has_value());
        EXPECT_EQ(res.error(), Error::kBadCrc);
    }

    // Unknown msg_type with valid CRC
    {
        auto bad = valid;
        bad[3] = b(0x7F);
        recompute_crc(bad);
        const auto res = decode_uplink(bad);
        ASSERT_FALSE(res.has_value());
        EXPECT_EQ(res.error(), Error::kUnknownMsgType);
    }

    // Wrong body_len for uplink msg_type with valid CRC
    {
        std::array<std::byte, kHeaderSize + 16 + kCrcSize> short_body{};
        const auto n = encode_frame_envelope(
            MsgType::kUplinkArmCommand, 1u, 16u,
            [](detail::ByteWriter& w) -> bool {
                for (int i = 0; i < 16; ++i) {
                    if (!w.write_u8(0)) {
                        return false;
                    }
                }
                return true;
            },
            short_body);
        ASSERT_TRUE(n.has_value());
        const auto res = decode_uplink(std::span{short_body}.first(*n));
        ASSERT_FALSE(res.has_value());
        EXPECT_EQ(res.error(), Error::kInvalidBodyLength);
    }

    // Valid CRC frame containing NaN angle
    {
        auto bad = valid;
        const std::uint32_t nan_bits = 0x7FC00000u;
        bad[12] = b(static_cast<std::uint8_t>(nan_bits & 0xFFu));
        bad[13] = b(static_cast<std::uint8_t>((nan_bits >> 8u) & 0xFFu));
        bad[14] = b(static_cast<std::uint8_t>((nan_bits >> 16u) & 0xFFu));
        bad[15] = b(static_cast<std::uint8_t>((nan_bits >> 24u) & 0xFFu));
        recompute_crc(bad);
        const auto res = decode_uplink(bad);
        ASSERT_FALSE(res.has_value());
        EXPECT_EQ(res.error(), Error::kNonFiniteValue);
    }

    // Valid CRC frame containing invalid mode
    {
        auto bad = valid;
        bad[8] = b(42);
        recompute_crc(bad);
        const auto res = decode_uplink(bad);
        ASSERT_FALSE(res.has_value());
        EXPECT_EQ(res.error(), Error::kInvalidMode);
    }
}

TEST(CustomArmProtocolTest, ForwardCompatibleFlagsAndReserved) {
    UplinkArmCommand cmd{};
    cmd.mode = ControlMode::kJointSync;
    cmd.set_enable(true);
    cmd.set_gripper_closed(true);
    cmd.joint_angles = {0.1f, 0.2f, 0.3f, 0.4f, 0.5f, 0.6f, 0.7f};

    std::array<std::byte, kUplinkFrameSize> wire{};
    ASSERT_TRUE(encode_uplink(cmd, 9u, wire).has_value());

    // Simulate future sender populating reserved byte and upper flag bits.
    wire[9] = b(0xAB);
    write_u16_le(wire, 10, static_cast<std::uint16_t>(cmd.flags | (1u << 12)));
    recompute_crc(wire);

    const auto decoded = decode_uplink(wire);
    ASSERT_TRUE(decoded.has_value());
    EXPECT_TRUE(decoded->command.enable());
    EXPECT_FALSE(decoded->command.estop());
    EXPECT_TRUE(decoded->command.gripper_closed());
    EXPECT_EQ(decoded->command.joint_angles, cmd.joint_angles);
}

TEST(CustomArmProtocolTest, UnifiedEnvelopeSupportsDownlinkSize) {
    constexpr std::uint16_t kSyntheticDownlinkBodyLen = 280; // > 255, <= 300
    std::array<std::byte, kDownlinkMaxPayloadBytes> buf{};

    const auto encoded_len = encode_frame_envelope(
        MsgType::kDownlinkArmState, 42u, kSyntheticDownlinkBodyLen,
        [](detail::ByteWriter& w) -> bool {
            for (std::uint16_t i = 0; i < kSyntheticDownlinkBodyLen; ++i) {
                if (!w.write_u8(static_cast<std::uint8_t>(i & 0xFFu))) {
                    return false;
                }
            }
            return true;
        },
        buf);
    ASSERT_TRUE(encoded_len.has_value());
    EXPECT_EQ(*encoded_len, kHeaderSize + kSyntheticDownlinkBodyLen + kCrcSize);

    const auto frame = std::span{buf}.first(*encoded_len);
    const auto env = decode_frame_envelope(frame);
    ASSERT_TRUE(env.has_value());
    EXPECT_EQ(env->header.msg_type, MsgType::kDownlinkArmState);
    EXPECT_EQ(env->header.seq, 42u);
    EXPECT_EQ(env->header.body_len, kSyntheticDownlinkBodyLen);
    EXPECT_EQ(env->body.size(), kSyntheticDownlinkBodyLen);
    EXPECT_EQ(u8(env->body[279]), 279u & 0xFFu);

    // Passing a downlink frame to decode_uplink should cleanly return kUnknownMsgType.
    const auto wrong_decode = decode_uplink(frame);
    ASSERT_FALSE(wrong_decode.has_value());
    EXPECT_EQ(wrong_decode.error(), Error::kUnknownMsgType);
}

} // namespace
