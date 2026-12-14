#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <string>

#include <custom_arm_protocol/protocol.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <rclcpp/logging.hpp>
#include <rclcpp/node.hpp>
#include <rclcpp/node_options.hpp>
#include <rmcs_executor/component.hpp>
#include <rmcs_terminal_bridge/types.hpp>

namespace rmcs_core::controller::arm {

/// @brief Encodes 7-DOF joint state and control switches into custom_arm_protocol for rmcs_terminal_bridge.
class CustomArmTerminalSender final
    : public rmcs_executor::Component
    , public rclcpp::Node {
public:
    CustomArmTerminalSender()
        : Node{
              get_component_name(),
              rclcpp::NodeOptions{}.automatically_declare_parameters_from_overrides(true)} {
        for (std::size_t i = 0; i < custom_arm_protocol::kNumJoints; ++i) {
            register_input(
                "/arm/joint_" + std::to_string(i + 1) + "/theta", joint_theta_[i], false);
        }
        register_input("/arm/custom_control/enable", enable_, false);
        register_input("/arm/custom_control/estop", estop_, false);
        register_input("/arm/custom_control/gripper_closed", gripper_closed_, false);

        register_output(
            "/terminal/custom_control", custom_control_, rmcs_terminal_bridge::CustomControlData{});
    }

    void update() override {
        const bool enabled = enable_.ready() && *enable_;
        const bool estop = estop_.ready() && *estop_;
        const bool gripper_closed = gripper_closed_.ready() && *gripper_closed_;

        custom_arm_protocol::UplinkArmCommand cmd{};
        cmd.set_enable(enabled);
        cmd.set_estop(estop);
        cmd.set_gripper_closed(gripper_closed);
        cmd.mode = (enabled && !estop) ? custom_arm_protocol::ControlMode::kJointSync
                                       : custom_arm_protocol::ControlMode::kIdle;

        bool all_finite = true;
        for (std::size_t i = 0; i < custom_arm_protocol::kNumJoints; ++i) {
            if (!joint_theta_[i].ready()) {
                cmd.joint_angles[i] = 0.0F;
                continue;
            }
            const double angle = *joint_theta_[i];
            if (!std::isfinite(angle)) {
                all_finite = false;
                break;
            }
            cmd.joint_angles[i] = static_cast<float>(angle);
        }

        if (!all_finite) {
            cmd.mode = custom_arm_protocol::ControlMode::kIdle;
            cmd.set_enable(false);
            cmd.joint_angles.fill(0.0F);
        }

        const auto encoded_len =
            custom_arm_protocol::encode_uplink(cmd, seq_++, custom_control_->data);
        if (encoded_len) {
            custom_control_->size = static_cast<std::uint16_t>(*encoded_len);
        } else {
            RCLCPP_WARN_THROTTLE(
                get_logger(), *get_clock(), 5000, "custom_arm_protocol encode failed: %.*s",
                static_cast<int>(custom_arm_protocol::to_string(encoded_len.error()).size()),
                custom_arm_protocol::to_string(encoded_len.error()).data());
        }
    }

private:
    std::array<InputInterface<double>, custom_arm_protocol::kNumJoints> joint_theta_{};
    InputInterface<bool> enable_;
    InputInterface<bool> estop_;
    InputInterface<bool> gripper_closed_;

    OutputInterface<rmcs_terminal_bridge::CustomControlData> custom_control_;
    std::uint16_t seq_{0};
};

/// @brief Pure-software 7-DOF synthetic arm source for local terminal bridge verification.
class MockArmSource final
    : public rmcs_executor::Component
    , public rclcpp::Node {
public:
    MockArmSource()
        : Node{
              get_component_name(),
              rclcpp::NodeOptions{}.automatically_declare_parameters_from_overrides(true)} {
        if (has_parameter("scenario")) {
            scenario_ = get_parameter("scenario").as_string();
        }
        for (std::size_t i = 0; i < custom_arm_protocol::kNumJoints; ++i) {
            register_output("/arm/joint_" + std::to_string(i + 1) + "/theta", joint_theta_[i], 0.0);
        }
        register_output("/arm/custom_control/enable", enable_, true);
        register_output("/arm/custom_control/estop", estop_, false);
        register_output("/arm/custom_control/gripper_closed", gripper_closed_, false);
    }

    void update() override {
        const double t = static_cast<double>(tick_) * 0.001;
        for (std::size_t i = 0; i < custom_arm_protocol::kNumJoints; ++i) {
            *joint_theta_[i] = 0.5 * std::sin(t + 0.3 * static_cast<double>(i));
        }

        if (scenario_ == "fault_cycle") {
            const std::uint64_t phase = tick_ % 2000;
            if (phase < 500) {
                *enable_ = true;
                *estop_ = false;
                *gripper_closed_ = false;
            } else if (phase < 1000) {
                *joint_theta_[2] = std::numeric_limits<double>::quiet_NaN();
                *enable_ = true;
                *estop_ = false;
                *gripper_closed_ = false;
            } else if (phase < 1500) {
                *enable_ = true;
                *estop_ = true;
                *gripper_closed_ = true;
            } else {
                *enable_ = true;
                *estop_ = false;
                *gripper_closed_ = true;
            }
        } else {
            *enable_ = true;
            *estop_ = false;
            *gripper_closed_ = ((tick_ / 500) % 2) == 1;
        }
        ++tick_;
    }

private:
    std::string scenario_{"normal"};
    std::array<OutputInterface<double>, custom_arm_protocol::kNumJoints> joint_theta_{};
    OutputInterface<bool> enable_;
    OutputInterface<bool> estop_;
    OutputInterface<bool> gripper_closed_;
    std::uint64_t tick_{0};
};

} // namespace rmcs_core::controller::arm

PLUGINLIB_EXPORT_CLASS(rmcs_core::controller::arm::CustomArmTerminalSender, rmcs_executor::Component)
PLUGINLIB_EXPORT_CLASS(rmcs_core::controller::arm::MockArmSource, rmcs_executor::Component)
