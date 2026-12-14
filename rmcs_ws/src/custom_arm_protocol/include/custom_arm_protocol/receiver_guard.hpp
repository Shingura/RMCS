#pragma once

#include <custom_arm_protocol/protocol.hpp>

#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <string_view>

namespace custom_arm_protocol {

enum class GuardState : std::uint8_t {
    kWaiting = 0,
    kIdle = 1,
    kEstop = 2,
    kWaitingAlignment = 3,
    kActive = 4,
    kTimeout = 5,
};

constexpr std::string_view to_string(GuardState state) noexcept {
    switch (state) {
    case GuardState::kWaiting: return "waiting";
    case GuardState::kIdle: return "idle";
    case GuardState::kEstop: return "estop";
    case GuardState::kWaitingAlignment: return "waiting_alignment";
    case GuardState::kActive: return "active";
    case GuardState::kTimeout: return "timeout";
    }
    return "unknown";
}

struct UplinkGuardConfig {
    std::int64_t watchdog_timeout_ns = 200'000'000;
    std::int64_t seq_resync_timeout_ns = 1'000'000'000;
    float max_engage_joint_error_rad = 0.25F;
};

struct UplinkGuardStats {
    std::uint64_t rx_total{0};
    std::uint64_t rx_decode_errors{0};
    std::uint64_t rx_stale_or_reordered{0};
    std::uint64_t rx_accepted{0};
    std::uint64_t watchdog_timeouts{0};
    std::uint64_t seq_resyncs{0};
    std::uint64_t alignment_blocks{0};
    std::optional<Error> last_decode_error{};
};

/// @brief Raw custom-control payload container passed from image transmission parser to receiver.
struct RawUplinkPacket {
    std::array<std::byte, kUplinkMaxPayloadBytes> data{};
    std::uint16_t size{0};
    std::uint64_t rx_count{0};
};

/// @brief Main-arm receiver safety state machine for v1 7-DOF uplink frames.
/// Handles CRC/decode validation, sequence anti-reorder & reboot resync,
/// watchdog timeout fallback, ESTOP/Idle gating, and soft-takeover alignment.
class UplinkSessionGuard {
public:
    explicit constexpr UplinkSessionGuard(UplinkGuardConfig config = {}) noexcept
        : config_(config) {}

    constexpr void reset() noexcept {
        state_ = GuardState::kWaiting;
        has_last_seq_ = false;
        last_seq_ = 0;
        last_valid_rx_ns_ = 0;
        last_frame_.reset();
    }

    constexpr void reset_stats() noexcept { stats_ = {}; }

    /// @brief Feed one received raw frame (exact payload bytes, e.g. 0x0311 data_length).
    /// @return true if frame decoded cleanly and passed sequence monotonicity checks.
    [[nodiscard]] bool on_frame(
        std::span<const std::byte> raw_frame, std::int64_t now_ns,
        std::optional<std::array<float, kNumJoints>> actual_angles = std::nullopt) noexcept {
        ++stats_.rx_total;

        const auto decoded = decode_uplink(raw_frame);
        if (!decoded) {
            ++stats_.rx_decode_errors;
            stats_.last_decode_error = decoded.error();
            return false;
        }

        if (has_last_seq_) {
            if ((now_ns - last_valid_rx_ns_) >= config_.seq_resync_timeout_ns) {
                ++stats_.seq_resyncs;
                state_ = GuardState::kWaiting;
            } else {
                const auto delta = static_cast<std::uint16_t>(decoded->header.seq - last_seq_);
                if (delta == 0u || delta >= 0x8000u) {
                    ++stats_.rx_stale_or_reordered;
                    return false;
                }
            }
        }

        has_last_seq_ = true;
        last_seq_ = decoded->header.seq;
        last_valid_rx_ns_ = now_ns;
        last_frame_ = *decoded;
        ++stats_.rx_accepted;

        state_ = evaluate_state(decoded->command, actual_angles);
        return true;
    }

    /// @brief Advance watchdog and alignment checks on each control loop tick.
    GuardState update(
        std::int64_t now_ns,
        std::optional<std::array<float, kNumJoints>> actual_angles = std::nullopt) noexcept {
        if (has_last_seq_ && state_ != GuardState::kTimeout
            && (now_ns - last_valid_rx_ns_) > config_.watchdog_timeout_ns) {
            state_ = GuardState::kTimeout;
            ++stats_.watchdog_timeouts;
        } else if (
            state_ == GuardState::kWaitingAlignment && last_frame_.has_value()
            && actual_angles.has_value()) {
            if (is_aligned(last_frame_->command.joint_angles, *actual_angles)) {
                state_ = GuardState::kActive;
            }
        }
        return state_;
    }

    [[nodiscard]] constexpr GuardState state() const noexcept { return state_; }
    [[nodiscard]] constexpr bool active() const noexcept { return state_ == GuardState::kActive; }
    [[nodiscard]] constexpr const std::optional<DecodedUplinkFrame>& latest_frame() const noexcept {
        return last_frame_;
    }
    [[nodiscard]] constexpr const UplinkGuardStats& stats() const noexcept { return stats_; }
    [[nodiscard]] constexpr std::int64_t last_valid_rx_ns() const noexcept {
        return last_valid_rx_ns_;
    }

private:
    [[nodiscard]] bool is_aligned(
        const std::array<float, kNumJoints>& target,
        const std::array<float, kNumJoints>& actual) const noexcept {
        for (std::size_t i = 0; i < kNumJoints; ++i) {
            if (!std::isfinite(actual[i])) {
                return false;
            }
            if (std::abs(target[i] - actual[i]) > config_.max_engage_joint_error_rad) {
                return false;
            }
        }
        return true;
    }

    [[nodiscard]] GuardState evaluate_state(
        const UplinkArmCommand& cmd,
        const std::optional<std::array<float, kNumJoints>>& actual_angles) noexcept {
        if (cmd.estop()) {
            return GuardState::kEstop;
        }
        if (!cmd.enable() || cmd.mode != ControlMode::kJointSync) {
            return GuardState::kIdle;
        }
        if (state_ == GuardState::kActive) {
            return GuardState::kActive;
        }
        if (config_.max_engage_joint_error_rad > 0.0F && actual_angles.has_value()) {
            if (!is_aligned(cmd.joint_angles, *actual_angles)) {
                ++stats_.alignment_blocks;
                return GuardState::kWaitingAlignment;
            }
        }
        return GuardState::kActive;
    }

    UplinkGuardConfig config_{};
    GuardState state_{GuardState::kWaiting};
    bool has_last_seq_{false};
    std::uint16_t last_seq_{0};
    std::int64_t last_valid_rx_ns_{0};
    std::optional<DecodedUplinkFrame> last_frame_{};
    UplinkGuardStats stats_{};
};

} // namespace custom_arm_protocol
