#pragma once

#include "controller/arm/arm_MTC/MTC_dictionary.hpp"
#include "controller/arm/arm_MTC/MTC_step.hpp"

#include <array>
#include <cstdint>
#include <numbers>
#include <string>
#include <utility>
#include <vector>

namespace rmcs_core::controller::arm::MTC {
namespace detail {

inline constexpr const char* kArmGroup = "alliance_arm";
inline constexpr const char* kIkFrame = "link_6";
inline constexpr double kCartesianVelocityScaling = 0.3;
inline constexpr double kCartesianAccelerationScaling = 0.1;

struct LinearStep {
    DirectionTarget direction;
    double min_distance = 0.0;
    double max_distance = 0.1;
    double step_size = 0.001;
    double timeout = 3.0;
};

struct RotationStep {
    std::string frame_id = "base_link";
    std::array<double, 3> axis_point{0.0, 0.0, 0.0};
    std::array<double, 3> axis_direction{0.0, 0.0, 1.0};
    double min_distance = 0.0;
    double max_distance = 0.0;
    double step_size = 0.001;
    double timeout = 100.0;
};

inline MotionConfig make_cartesian_motion(double step_size, double timeout) {
    return MotionConfig{
        .solver = CartesianPathConfig{.step_size = step_size},
        .velocity_scaling = kCartesianVelocityScaling,
        .acceleration_scaling = kCartesianAccelerationScaling,
        .timeout = timeout};
}

inline Dictionary::Block serial_block(std::string name, std::vector<NodeConfig> children) {
    return {ContainerConfig{
        .name = std::move(name), .type = ContainerType::Serial, .children = std::move(children)}};
}

inline StageConfig move_to_pose(
    std::string name, PoseTarget target, MotionConfig motion = MotionConfig{},
    std::uint32_t max_ik_solutions = 1) {
    return Step::makeMoveTo(
        std::move(name), MoveToConfig{
                            .goal = makePoseGoal(std::move(target)),
                            .motion = std::move(motion),
                            .group = kArmGroup,
                            .ik_frame = kIkFrame,
                            .use_ik_frame = true,
                            .max_ik_solutions = max_ik_solutions});
}

inline Dictionary::Block pose_block(
    std::string name, std::string stage_name, PoseTarget target,
    MotionConfig motion = MotionConfig{}, std::uint32_t max_ik_solutions = 1) {
    return serial_block(
        std::move(name), {move_to_pose(
                             std::move(stage_name), std::move(target), std::move(motion),
                             max_ik_solutions)});
}

inline StageConfig move_linear(std::string name, LinearStep step) {
    return Step::makeMoveRelative(
        std::move(name), MoveRelativeConfig{
                            .direction = makeDirection(std::move(step.direction)),
                            .min_distance = step.min_distance,
                            .max_distance = step.max_distance,
                            .motion = make_cartesian_motion(step.step_size, step.timeout),
                            .group = kArmGroup,
                            .ik_frame = kIkFrame});
}

inline StageConfig move_rotation(std::string name, RotationStep step) {
    return Step::makeMoveRelative(
        std::move(name), MoveRelativeConfig{
                            .direction = makeRotationDirection({
                                .frame_id = std::move(step.frame_id),
                                .axis_point = step.axis_point,
                                .axis_direction = step.axis_direction,
                            }),
                            .min_distance = step.min_distance,
                            .max_distance = step.max_distance,
                            .motion = make_cartesian_motion(step.step_size, step.timeout),
                            .group = kArmGroup,
                            .ik_frame = kIkFrame});
}

} // namespace detail

/* --- 动作字典表 --- */

inline auto make_mtc_parameter_map() {
    using detail::move_linear;
    using detail::move_rotation;
    using detail::move_to_pose;
    using detail::pose_block;
    using detail::serial_block;

    Dictionary::Entries entries;

    // 基础与通用

    // 起点
    entries["current_start"] = {
        Step::makeCurrentState("current_start", CurrentStateConfig{.timeout = 3.0})};

    // 输出当前位姿用于标定
    entries["test"] = {Step::makeLogPose("log_pose")};

    // 行驶姿态
    entries["auto_walk"] = pose_block(
        "auto_walk", "auto_walk_state",
        {
            .frame_id = "base_link",
            .x = 0.183,
            .y = -0.013,
            .z = 0.200,
            .roll = 2.823,
            .pitch = -1.055,
            .yaw = -2.883,
        });

    /* --- 四矿仓预设位姿 --- */

    // 左前预取矿
    entries["extra_left_front"] = pose_block(
        "extra_left_front", "extra_left_front_pre_grasp",
        {
            .frame_id = "base_link",
            .x = -0.142,
            .y = 0.128,
            .z = 0.165,
            .roll = 0.001,
            .pitch = -1.550,
            .yaw = 3.116,
        });

    // 左前预存矿
    entries["store_left_front"] = pose_block(
        "store_left_front", "store_left_front_pre_place",
        {
            .frame_id = "base_link",
            .x = 0.520,
            .y = 0.0,
            .z = 0.471,
            .roll = -0.785,
            .pitch = -1.571,
            .yaw = 0.785,
        });

    // 左后预取矿
    entries["extra_left_back"] = pose_block(
        "extra_left_back", "extra_left_back_pre_grasp",
        {
            .frame_id = "base_link",
            .x = -0.142,
            .y = 0.128,
            .z = 0.165,
            .roll = 0.001,
            .pitch = -1.550,
            .yaw = 3.116,
        });

    // 左后预存矿（由 store_right_back 沿 XZ 平面对称镜像得到，后续可按实车标定微调）
    entries["store_left_back"] = pose_block(
        "store_left_back", "store_left_back_pre_place",
        {
            .frame_id = "base_link",
            .x = -0.453,
            .y = 0.108,
            .z = 0.320,
            .roll = -1.188,
            .pitch = -1.510,
            .yaw = -2.380,
        },
        MotionConfig{}, 16);

    // 右前预取矿
    entries["extra_right_front"] = pose_block(
        "extra_right_front", "extra_right_front_pre_grasp",
        {
            .frame_id = "base_link",
            .x = -0.217,
            .y = -0.143,
            .z = 0.175,
            .roll = 1.490,
            .pitch = -1.478,
            .yaw = 2.210,
        });

    // 右前预存矿
    entries["store_right_front"] = pose_block(
        "store_right_front", "store_right_front_pre_place",
        {
            .frame_id = "base_link",
            .x = -0.310,
            .y = -0.185,
            .z = 0.324,
            .roll = 1.490,
            .pitch = -1.478,
            .yaw = 2.210,
        },
        MotionConfig{}, 16);

    // 右后预取矿
    entries["extra_right_back"] = pose_block(
        "extra_right_back", "extra_right_back_pre_grasp",
        {
            .frame_id = "base_link",
            .x = -0.355,
            .y = -0.073,
            .z = 0.173,
            .roll = 1.188,
            .pitch = -1.510,
            .yaw = 2.380,
        });

    // 右后预存矿
    entries["store_right_back"] = pose_block(
        "store_right_back", "store_right_back_pre_place",
        {
            .frame_id = "base_link",
            .x = -0.453,
            .y = -0.108,
            .z = 0.320,
            .roll = 1.188,
            .pitch = -1.510,
            .yaw = 2.380,
        },
        MotionConfig{}, 16);

    /* --- 矿仓取放通用动作 --- */

    // 取矿动作
    entries["extra"] = serial_block(
        "extra",
        {
            Step::makeOpenGripper("open_before_extra"),
            Step::makeAllowCollisions("gimbal"),
            Step::makeAllowCollisions("unit"),
            Step::makeAllowObjectCollisions("unit", "gimbal"),
            move_linear(
                "approach",
                {
                    .direction = {.frame_id = "link_6", .dir_x = 0.0, .dir_y = 0.0, .dir_z = -1.0},
                    .min_distance = 0.09,
                    .max_distance = 0.10,
                    .step_size = 0.001,
                    .timeout = 3.0,
                }),
            Step::makeCloseGripper("close_gripper"),
            Step::makeAttachObject("unit"),
            move_linear(
                "lift_mine",
                {
                    .direction = {.frame_id = "link_6", .dir_x = 1.0, .dir_y = 0.0, .dir_z = 0.0},
                    .min_distance = 0.1,
                    .max_distance = 0.15,
                    .step_size = 0.002,
                    .timeout = 6.0,
                }),
            Step::makeForbidObjectCollisions("unit", "gimbal"),
            Step::makeForbidCollisions("gimbal"),
        });

    // 存矿动作
    entries["store"] = serial_block(
        "store",
        {
            Step::makeAllowCollisions("gimbal"),
            Step::makeAllowCollisions("unit"),
            Step::makeAllowObjectCollisions("unit", "gimbal"),
            move_linear(
                "lower",
                {
                    .direction = {.frame_id = "link_6", .dir_x = -1.0, .dir_y = 0.0, .dir_z = 0.0},
                    .min_distance = 0.1,
                    .max_distance = 0.15,
                    .step_size = 0.001,
                    .timeout = 3.0,
                }),
            Step::makeOpenGripper("release_gripper"),
            Step::makeDetachObject("unit"),
            move_linear(
                "retreat",
                {
                    .direction = {.frame_id = "link_6", .dir_x = 0.0, .dir_y = 0.0, .dir_z = 1.0},
                    .min_distance = 0.05,
                    .max_distance = 0.13,
                    .step_size = 0.001,
                    .timeout = 3.0,
                }),
            Step::makeForbidCollisions("unit"),
            Step::makeForbidCollisions("gimbal"),
            Step::makeForbidObjectCollisions("unit", "gimbal"),
        });

    /* --- 兑换站与科技核心动作 --- */

    entries["tech_core_test"] = pose_block(
        "tech_core_test", "tech_core_test_pre_place",
        {
            .frame_id = "base_link",
            .x = 0.238,
            .y = -0.113,
            .z = 0.352,
            .roll = -1.809,
            .pitch = -0.769,
            .yaw = 1.571,
        },
        {.timeout = 20.0});

    // 预兑矿
    entries["tech_core_place"] = serial_block(
        "tech_core_place",
        {
            Step::makeAllowObjectCollisions("unit", "pillar"),
            Step::makeAllowCollisions("pillar"),
            move_linear(
                "tech_core_place_lower",
                {
                    .direction = {.frame_id = "link_6", .dir_x = -1.0, .dir_y = 0.0, .dir_z = 0.0},
                    .min_distance = 0.1,
                    .max_distance = 0.15,
                    .step_size = 0.001,
                    .timeout = 3.0,
                }),
            Step::makeDetachObject("unit"),
        });

    // 推动能量单元与兑换站柱
    entries["push"] = serial_block(
        "push",
        {
            Step::makeAllowCollisions("unit"),
            Step::makeAllowCollisions("pillar"),
            Step::makeAllowObjectCollisions("unit", "pillar"),
            Step::makeAllowObjectCollisions("exchange", "pillar"),
            Step::makeAttachObject("unit"),
            Step::makeAttachObject("pillar"),
            move_linear(
                "tech_core_push",
                {
                    .direction = {.frame_id = "link_6", .dir_x = 0.0, .dir_y = 0.0, .dir_z = -1.0},
                    .min_distance = 0.1,
                    .max_distance = 0.1,
                    .step_size = 0.005,
                    .timeout = 3.0,
                }),
            Step::makeDetachObject("pillar"),
            Step::makeDetachObject("unit"),
        });

    // 绕兑换站旋转轴转动
    entries["rotate_P"] = serial_block(
        "rotate_P", {
                        Step::makeAllowCollisions("unit"),
                        Step::makeAllowCollisions("pillar"),
                        Step::makeAllowCollisions("exchange"),
                        Step::makeAllowObjectCollisions("unit", "pillar"),
                        Step::makeAllowObjectCollisions("exchange", "pillar"),
                        Step::makeAllowObjectCollisions("exchange", "unit"),
                        Step::makeAttachObject("unit"),
                        Step::makeAttachObject("pillar"),
                        move_rotation(
                            "tech_core_rotate_P",
                            {
                                .frame_id = "base_link",
                                .axis_point = {0.4547, -0.3480, 0.1983},
                                .axis_direction = {-0.2358, -0.6758, 0.6983},
                                .min_distance = -std::numbers::pi / 4 * 2,
                                .max_distance = -std::numbers::pi / 4 * 2,
                                .step_size = 0.005,
                                .timeout = 100.0,
                            }),
                        Step::makeDetachObject("pillar"),
                        Step::makeDetachObject("unit"),
                    });

    entries["rotate_Q"] = serial_block(
        "rotate_Q", {
                        Step::makeAllowCollisions("unit"),
                        Step::makeAllowCollisions("pillar"),
                        Step::makeAllowCollisions("exchange"),
                        Step::makeAllowObjectCollisions("unit", "pillar"),
                        Step::makeAllowObjectCollisions("exchange", "pillar"),
                        Step::makeAllowObjectCollisions("exchange", "unit"),
                        Step::makeAttachObject("unit"),
                        Step::makeAttachObject("pillar"),
                        move_rotation(
                            "tech_core_rotate_Q",
                            {
                                .frame_id = "base_link",
                                .axis_point = {0.4547, -0.3113, 0.2338},
                                .axis_direction = {-0.0001, 0.7186, 0.6954},
                                .min_distance = 0,
                                .max_distance = std::numbers::pi / 2,
                                .step_size = 0.001,
                                .timeout = 100.0,
                            }),
                        Step::makeDetachObject("pillar"),
                        Step::makeDetachObject("unit"),
                    });

    // 退出兑换动作
    entries["tech_core_exit"] = serial_block(
        "tech_core_exit",
        {
            Step::makeOpenGripper("open_before_exit"),
            move_linear(
                "tech_core_gripper_exit",
                {
                    .direction = {.frame_id = "link_6", .dir_x = 0.0, .dir_y = 0.0, .dir_z = 1.0},
                    .min_distance = 0.07,
                    .max_distance = 0.15,
                    .step_size = 0.001,
                    .timeout = 3.0,
                }),
            Step::makeForbidCollisions("unit"),
        });

    // 视觉自动取矿动作
    entries["energy_trace_pickup"] = serial_block(
        "energy_trace_pickup",
        {
            Step::makeOpenGripper("energy_trace_open_gripper"),
            Step::makeForbidCollisions("energy_trace_forbid_hub_before_approach", "hub"),
            move_to_pose("energy_trace_pre_grasp", {.frame_id = "base_link"}, MotionConfig{}, 16),
            Step::makeAllowCollisions("energy_trace_allow_hub_for_grasp", "hub"),
            move_linear(
                "energy_trace_approach",
                {
                    .direction = {.frame_id = "link_6", .dir_x = 0.0, .dir_y = 0.0, .dir_z = -1.0},
                    .min_distance = 0.115,
                    .max_distance = 0.125,
                    .step_size = 0.001,
                    .timeout = 3.0,
                }),
            Step::makeCloseGripper("energy_trace_close_gripper"),
            move_linear(
                "energy_trace_retreat",
                {
                    .direction = {.frame_id = "link_6", .dir_x = 1.0, .dir_y = 0.0, .dir_z = 0.0},
                    .min_distance = 0.10,
                    .max_distance = 0.12,
                    .step_size = 0.002,
                    .timeout = 6.0,
                }),
            Step::makeForbidCollisions("energy_trace_forbid_hub_after_retreat", "hub"),
        });

    // 视觉自动存矿动作
    entries["energy_trace_store"] = serial_block(
        "energy_trace_store",
        {
            Step::makeAllowCollisions("energy_trace_allow_gimbal_for_store", "gimbal"),
            move_linear(
                "energy_trace_store_lower",
                {
                    .direction = {.frame_id = "link_6", .dir_x = -1.0, .dir_y = 0.0, .dir_z = 0.0},
                    .min_distance = 0.10,
                    .max_distance = 0.15,
                    .step_size = 0.001,
                    .timeout = 3.0,
                }),
            Step::makeOpenGripper("energy_trace_release_gripper"),
            move_linear(
                "energy_trace_store_retreat",
                {
                    .direction = {.frame_id = "link_6", .dir_x = 0.0, .dir_y = 0.0, .dir_z = 1.0},
                    .min_distance = 0.05,
                    .max_distance = 0.13,
                    .step_size = 0.001,
                    .timeout = 3.0,
                }),
            Step::makeForbidCollisions("energy_trace_forbid_gimbal_after_store", "gimbal"),
        });

    return entries;
}

inline auto make_default_dictionary() { return Dictionary(make_mtc_parameter_map()); }

} // namespace rmcs_core::controller::arm::MTC
