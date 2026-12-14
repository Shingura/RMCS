#include <custom_arm_protocol/receiver_guard.hpp>

#include <gtest/gtest.h>

#include <array>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <span>

namespace {

using namespace custom_arm_protocol;

constexpr std::int64_t ms(std::int64_t v) noexcept {
    return v * 1'000'000;
}

std::array<std::byte, kUplinkFrameSize> make_frame(
    std::uint16_t seq, ControlMode mode, bool enable, bool estop, bool gripper_closed,
    std::array<float, kNumJoints> angles) {
    UplinkArmCommand cmd{};
    cmd.mode = mode;
    cmd.set_enable(enable);
    cmd.set_estop(estop);
    cmd.set_gripper_closed(gripper_closed);
    cmd.joint_angles = angles;

    std::array<std::byte, kUplinkFrameSize> buf{};
    const auto len = encode_uplink(cmd, seq, buf);
    EXPECT_TRUE(len.has_value());
    return buf;
}

TEST(UplinkReceiverGuardTest, InitialWaitingAndNormalActivation) {
    UplinkSessionGuard guard{};
    EXPECT_EQ(guard.state(), GuardState::kWaiting);
    EXPECT_FALSE(guard.active());
    EXPECT_FALSE(guard.latest_frame().has_value());
    EXPECT_EQ(guard.update(ms(100)), GuardState::kWaiting);

    const std::array<float, kNumJoints> actual{0.1F, -0.2F, 0.3F, 0.0F, 0.4F, -0.5F, 0.2F};
    const auto idle_frame = make_frame(1u, ControlMode::kIdle, false, false, false, actual);
    EXPECT_TRUE(guard.on_frame(idle_frame, ms(110), actual));
    EXPECT_EQ(guard.state(), GuardState::kIdle);
    EXPECT_FALSE(guard.active());

    const auto active_frame = make_frame(2u, ControlMode::kJointSync, true, false, true, actual);
    EXPECT_TRUE(guard.on_frame(active_frame, ms(125), actual));
    EXPECT_EQ(guard.state(), GuardState::kActive);
    EXPECT_TRUE(guard.active());
    ASSERT_TRUE(guard.latest_frame().has_value());
    EXPECT_TRUE(guard.latest_frame()->command.gripper_closed());
    EXPECT_EQ(guard.stats().rx_accepted, 2u);
}

TEST(UplinkReceiverGuardTest, RejectsCorruptDuplicateReorderedAndHandlesWraparound) {
    UplinkSessionGuard guard{};
    const std::array<float, kNumJoints> angles{0.0F, 0.1F, 0.2F, 0.3F, 0.4F, 0.5F, 0.6F};

    const auto f1 = make_frame(65534u, ControlMode::kJointSync, true, false, false, angles);
    const auto f2 = make_frame(65535u, ControlMode::kJointSync, true, false, false, angles);
    const auto f3 = make_frame(0u, ControlMode::kJointSync, true, false, false, angles);
    const auto f4 = make_frame(2u, ControlMode::kJointSync, true, false, true, angles);

    EXPECT_TRUE(guard.on_frame(f1, ms(10), angles));
    EXPECT_TRUE(guard.on_frame(f2, ms(25), angles));
    EXPECT_TRUE(guard.on_frame(f3, ms(40), angles));
    EXPECT_TRUE(guard.on_frame(f4, ms(55), angles));

    // Duplicate seq=2 must be rejected without resetting last_valid_rx_ns.
    EXPECT_FALSE(guard.on_frame(f4, ms(70), angles));
    EXPECT_EQ(guard.last_valid_rx_ns(), ms(55));
    EXPECT_EQ(guard.stats().rx_stale_or_reordered, 1u);

    // Reordered older seq=0 or 65535 across wraparound must be rejected.
    EXPECT_FALSE(guard.on_frame(f3, ms(75), angles));
    EXPECT_FALSE(guard.on_frame(f2, ms(80), angles));
    EXPECT_EQ(guard.stats().rx_stale_or_reordered, 3u);

    // Corrupted frame must be rejected with rx_decode_errors incremented.
    auto corrupt = make_frame(3u, ControlMode::kJointSync, true, false, false, angles);
    corrupt[15] ^= static_cast<std::byte>(0x04);
    EXPECT_FALSE(guard.on_frame(corrupt, ms(90), angles));
    EXPECT_EQ(guard.stats().rx_decode_errors, 1u);
    EXPECT_EQ(guard.stats().last_decode_error, Error::kBadCrc);
    EXPECT_EQ(guard.last_valid_rx_ns(), ms(55));
    EXPECT_TRUE(guard.latest_frame()->command.gripper_closed());
}

TEST(UplinkReceiverGuardTest, WatchdogTimeoutAndRecovery) {
    UplinkGuardConfig cfg{};
    cfg.watchdog_timeout_ns = ms(200);
    cfg.seq_resync_timeout_ns = ms(1000);
    cfg.max_engage_joint_error_rad = 0.25F;
    UplinkSessionGuard guard{cfg};

    const std::array<float, kNumJoints> actual{0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F};
    const auto f1 = make_frame(10u, ControlMode::kJointSync, true, false, false, actual);
    EXPECT_TRUE(guard.on_frame(f1, ms(100), actual));
    EXPECT_EQ(guard.update(ms(290), actual), GuardState::kActive);

    // Beyond 200ms -> kTimeout
    EXPECT_EQ(guard.update(ms(305), actual), GuardState::kTimeout);
    EXPECT_FALSE(guard.active());
    EXPECT_EQ(guard.stats().watchdog_timeouts, 1u);
    // Repeated update while timed out should not increment timeout count again.
    EXPECT_EQ(guard.update(ms(350), actual), GuardState::kTimeout);
    EXPECT_EQ(guard.stats().watchdog_timeouts, 1u);

    // Recovery frame within alignment limit restores kActive.
    const auto f2 = make_frame(11u, ControlMode::kJointSync, true, false, false, actual);
    EXPECT_TRUE(guard.on_frame(f2, ms(360), actual));
    EXPECT_EQ(guard.state(), GuardState::kActive);
}

TEST(UplinkReceiverGuardTest, SenderRebootSeqResyncAfterSilence) {
    UplinkGuardConfig cfg{};
    cfg.watchdog_timeout_ns = ms(200);
    cfg.seq_resync_timeout_ns = ms(1000);
    cfg.max_engage_joint_error_rad = 0.25F;
    UplinkSessionGuard guard{cfg};

    const std::array<float, kNumJoints> actual{0.2F, 0.2F, 0.2F, 0.2F, 0.2F, 0.2F, 0.2F};
    const auto f_old = make_frame(500u, ControlMode::kJointSync, true, false, false, actual);
    EXPECT_TRUE(guard.on_frame(f_old, ms(100), actual));
    EXPECT_EQ(guard.update(ms(400), actual), GuardState::kTimeout);

    // Sender reboots and restarts from seq=0 after >= 1.0s silence.
    const auto f_reboot = make_frame(0u, ControlMode::kJointSync, true, false, false, actual);
    EXPECT_TRUE(guard.on_frame(f_reboot, ms(1100), actual));
    EXPECT_EQ(guard.stats().seq_resyncs, 1u);
    EXPECT_EQ(guard.state(), GuardState::kActive);
}

TEST(UplinkReceiverGuardTest, EstopOverridesEnableAndReengagementRequiresAlignment) {
    UplinkSessionGuard guard{};
    const std::array<float, kNumJoints> origin{0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F};
    const std::array<float, kNumJoints> far_target{1.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F};

    EXPECT_TRUE(guard.on_frame(
        make_frame(1u, ControlMode::kJointSync, true, false, false, origin), ms(10), origin));
    EXPECT_EQ(guard.state(), GuardState::kActive);

    // ESTOP overrides enable=true and mode=kJointSync.
    EXPECT_TRUE(guard.on_frame(
        make_frame(2u, ControlMode::kJointSync, true, true, false, far_target), ms(25), origin));
    EXPECT_EQ(guard.state(), GuardState::kEstop);
    EXPECT_FALSE(guard.active());

    // Clearing ESTOP while far from actual arm must block in kWaitingAlignment.
    EXPECT_TRUE(guard.on_frame(
        make_frame(3u, ControlMode::kJointSync, true, false, false, far_target), ms(40), origin));
    EXPECT_EQ(guard.state(), GuardState::kWaitingAlignment);
    EXPECT_EQ(guard.stats().alignment_blocks, 1u);
}

TEST(UplinkReceiverGuardTest, SoftTakeoverAlignmentGuard) {
    UplinkGuardConfig cfg{};
    cfg.max_engage_joint_error_rad = 0.25F;
    UplinkSessionGuard guard{cfg};

    const std::array<float, kNumJoints> actual{0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F};
    const std::array<float, kNumJoints> far_cmd{0.0F, 0.6F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F};
    const std::array<float, kNumJoints> near_cmd{0.0F, 0.20F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F};

    EXPECT_TRUE(guard.on_frame(
        make_frame(1u, ControlMode::kJointSync, true, false, false, far_cmd), ms(10), actual));
    EXPECT_EQ(guard.state(), GuardState::kWaitingAlignment);
    EXPECT_FALSE(guard.active());

    // Once user aligns slave arm close to actual master arm, guard engages.
    EXPECT_TRUE(guard.on_frame(
        make_frame(2u, ControlMode::kJointSync, true, false, false, near_cmd), ms(25), actual));
    EXPECT_EQ(guard.state(), GuardState::kActive);

    // While already active, fast motion (>0.25 rad ahead in one step) remains active.
    EXPECT_TRUE(guard.on_frame(
        make_frame(3u, ControlMode::kJointSync, true, false, false, far_cmd), ms(40), actual));
    EXPECT_EQ(guard.state(), GuardState::kActive);

    // update() can also transition from kWaitingAlignment -> kActive once actual catches up.
    guard.reset();
    EXPECT_TRUE(guard.on_frame(
        make_frame(10u, ControlMode::kJointSync, true, false, false, far_cmd), ms(100), actual));
    EXPECT_EQ(guard.state(), GuardState::kWaitingAlignment);
    const std::array<float, kNumJoints> moved_actual{0.0F, 0.55F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F};
    EXPECT_EQ(guard.update(ms(115), moved_actual), GuardState::kActive);
}

TEST(UplinkReceiverGuardTest, NonFiniteActualAnglesBlocksEngagement) {
    UplinkSessionGuard guard{};
    std::array<float, kNumJoints> actual{0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F};
    actual[4] = std::numeric_limits<float>::quiet_NaN();
    const std::array<float, kNumJoints> cmd_angles{0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F};

    EXPECT_TRUE(guard.on_frame(
        make_frame(1u, ControlMode::kJointSync, true, false, false, cmd_angles), ms(10), actual));
    EXPECT_EQ(guard.state(), GuardState::kWaitingAlignment);
    EXPECT_EQ(guard.stats().alignment_blocks, 1u);
}

} // namespace
