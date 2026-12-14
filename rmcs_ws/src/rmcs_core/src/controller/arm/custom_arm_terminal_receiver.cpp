#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <limits>
#include <memory>
#include <optional>
#include <span>
#include <string>

#include <custom_arm_protocol/receiver_guard.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <rclcpp/logging.hpp>
#include <rclcpp/node.hpp>
#include <rclcpp/node_options.hpp>
#include <rmcs_executor/component.hpp>

namespace rmcs_core::controller::arm {

/// @brief Main-arm receiver that decodes 0x0311 custom-control frames through UplinkSessionGuard.
class CustomArmTerminalReceiver final
    : public rmcs_executor::Component
    , public rclcpp::Node {
public:
    CustomArmTerminalReceiver()
        : Node{
              get_component_name(),
              rclcpp::NodeOptions{}.automatically_declare_parameters_from_overrides(true)} {
        custom_arm_protocol::UplinkGuardConfig cfg{};
        if (has_parameter("watchdog_timeout_ms")) {
            cfg.watchdog_timeout_ns = static_cast<std::int64_t>(
                get_parameter("watchdog_timeout_ms").as_double() * 1'000'000.0);
        }
        if (has_parameter("seq_resync_timeout_ms")) {
            cfg.seq_resync_timeout_ns = static_cast<std::int64_t>(
                get_parameter("seq_resync_timeout_ms").as_double() * 1'000'000.0);
        }
        if (has_parameter("max_engage_joint_error_rad")) {
            cfg.max_engage_joint_error_rad =
                static_cast<float>(get_parameter("max_engage_joint_error_rad").as_double());
        }
        guard_ = custom_arm_protocol::UplinkSessionGuard{cfg};

        register_input("/predefined/timestamp", timestamp_);
        register_input("/referee/image_transmission/custom_control", raw_packet_);
        for (std::size_t i = 0; i < custom_arm_protocol::kNumJoints; ++i) {
            register_input(
                "/arm/joint_" + std::to_string(i + 1) + "/theta", joint_theta_[i], false);
        }

        register_output("/arm/custom_control/rx/active", rx_active_, false);
        register_output(
            "/arm/custom_control/rx/state", rx_state_, custom_arm_protocol::GuardState::kWaiting);
        register_output("/arm/custom_control/rx/gripper_closed", gripper_closed_, false);
        for (std::size_t i = 0; i < custom_arm_protocol::kNumJoints; ++i) {
            register_output(
                "/arm/custom_control/rx/joint_" + std::to_string(i + 1) + "/target_theta",
                target_theta_[i], std::numeric_limits<double>::quiet_NaN());
        }
    }

    void update() override {
        if (!timestamp_.ready() || !raw_packet_.ready()) {
            return;
        }

        const auto actual_angles = read_actual_angles();
        const auto now_ns =
            std::chrono::duration_cast<std::chrono::nanoseconds>(timestamp_->time_since_epoch())
                .count();

        if (raw_packet_->rx_count != last_rx_count_) {
            last_rx_count_ = raw_packet_->rx_count;
            const std::size_t payload_len =
                std::min<std::size_t>(raw_packet_->size, raw_packet_->data.size());
            const std::span<const std::byte> payload{raw_packet_->data.data(), payload_len};
            if (!guard_.on_frame(payload, now_ns, actual_angles)) {
                const auto& stats = guard_.stats();
                if (stats.last_decode_error.has_value()) {
                    const auto err_sv =
                        custom_arm_protocol::to_string(*stats.last_decode_error);
                    RCLCPP_WARN_THROTTLE(
                        get_logger(), *get_clock(), 2000,
                        "custom_arm_protocol rx rejected (decode_errs=%llu stale=%llu last=%.*s)",
                        static_cast<unsigned long long>(stats.rx_decode_errors),
                        static_cast<unsigned long long>(stats.rx_stale_or_reordered),
                        static_cast<int>(err_sv.size()), err_sv.data());
                }
            }
        }

        const auto state = guard_.update(now_ns, actual_angles);
        *rx_state_ = state;
        *rx_active_ = (state == custom_arm_protocol::GuardState::kActive);

        if (state == custom_arm_protocol::GuardState::kActive && guard_.latest_frame().has_value()) {
            const auto& cmd = guard_.latest_frame()->command;
            *gripper_closed_ = cmd.gripper_closed();
            for (std::size_t i = 0; i < custom_arm_protocol::kNumJoints; ++i) {
                *target_theta_[i] = static_cast<double>(cmd.joint_angles[i]);
            }
        } else {
            for (std::size_t i = 0; i < custom_arm_protocol::kNumJoints; ++i) {
                *target_theta_[i] = std::numeric_limits<double>::quiet_NaN();
            }
        }
    }

private:
    [[nodiscard]] std::optional<std::array<float, custom_arm_protocol::kNumJoints>>
        read_actual_angles() const noexcept {
        std::array<float, custom_arm_protocol::kNumJoints> actual{};
        for (std::size_t i = 0; i < custom_arm_protocol::kNumJoints; ++i) {
            if (!joint_theta_[i].ready()) {
                return std::nullopt;
            }
            actual[i] = static_cast<float>(*joint_theta_[i]);
        }
        return actual;
    }

    custom_arm_protocol::UplinkSessionGuard guard_{};
    std::uint64_t last_rx_count_{0};

    InputInterface<std::chrono::steady_clock::time_point> timestamp_;
    InputInterface<custom_arm_protocol::RawUplinkPacket> raw_packet_;
    std::array<InputInterface<double>, custom_arm_protocol::kNumJoints> joint_theta_{};

    OutputInterface<bool> rx_active_;
    OutputInterface<custom_arm_protocol::GuardState> rx_state_;
    OutputInterface<bool> gripper_closed_;
    std::array<OutputInterface<double>, custom_arm_protocol::kNumJoints> target_theta_{};
};

/// @brief Pure-software test harness: feeds 0.0 rad joint feedback and prints decoded RX status.
/// Uses a partner Observer component so there is no dependency cycle with CustomArmTerminalReceiver.
class CustomArmReceiverTestHarness final : public rmcs_executor::Component {
    class Observer final : public rmcs_executor::Component {
    public:
        Observer() {
            register_input("/arm/custom_control/rx/active", rx_active_);
            register_input("/arm/custom_control/rx/state", rx_state_);
            register_input("/arm/custom_control/rx/gripper_closed", gripper_closed_);
            for (std::size_t i = 0; i < custom_arm_protocol::kNumJoints; ++i) {
                register_input(
                    "/arm/custom_control/rx/joint_" + std::to_string(i + 1) + "/target_theta",
                    target_theta_[i]);
            }
        }

        void update() override {
            const auto state = *rx_state_;
            const bool active = *rx_active_;
            const bool gripper = *gripper_closed_;
            const bool changed =
                !initialized_ || state != last_state_ || active != last_active_
                || gripper != last_gripper_;

            if (changed || tick_ % 50 == 0) {
                const auto state_sv = custom_arm_protocol::to_string(state);
                std::printf(
                    "RX_STATUS state=%.*s active=%d gripper=%d "
                    "j0=%.4f j1=%.4f j2=%.4f j3=%.4f j4=%.4f j5=%.4f j6=%.4f\n",
                    static_cast<int>(state_sv.size()), state_sv.data(), active ? 1 : 0,
                    gripper ? 1 : 0, *target_theta_[0], *target_theta_[1], *target_theta_[2],
                    *target_theta_[3], *target_theta_[4], *target_theta_[5], *target_theta_[6]);
                std::fflush(stdout);
                initialized_ = true;
                last_state_ = state;
                last_active_ = active;
                last_gripper_ = gripper;
            }
            ++tick_;
        }

    private:
        InputInterface<bool> rx_active_;
        InputInterface<custom_arm_protocol::GuardState> rx_state_;
        InputInterface<bool> gripper_closed_;
        std::array<InputInterface<double>, custom_arm_protocol::kNumJoints> target_theta_{};

        bool initialized_{false};
        custom_arm_protocol::GuardState last_state_{custom_arm_protocol::GuardState::kWaiting};
        bool last_active_{false};
        bool last_gripper_{false};
        std::uint64_t tick_{0};
    };

public:
    CustomArmReceiverTestHarness()
        : observer_(create_partner_component<Observer>(get_component_name() + "_observer")) {
        for (std::size_t i = 0; i < custom_arm_protocol::kNumJoints; ++i) {
            register_output(
                "/arm/joint_" + std::to_string(i + 1) + "/theta", joint_theta_[i], 0.0);
        }
    }

    void update() override {}

private:
    std::shared_ptr<Observer> observer_;
    std::array<OutputInterface<double>, custom_arm_protocol::kNumJoints> joint_theta_{};
};

} // namespace rmcs_core::controller::arm

PLUGINLIB_EXPORT_CLASS(
    rmcs_core::controller::arm::CustomArmTerminalReceiver, rmcs_executor::Component)
PLUGINLIB_EXPORT_CLASS(
    rmcs_core::controller::arm::CustomArmReceiverTestHarness, rmcs_executor::Component)
