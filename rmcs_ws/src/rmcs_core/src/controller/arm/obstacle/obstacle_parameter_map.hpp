#pragma once

#include "controller/arm/obstacle/obstacle_coordinates_map.hpp"
#include "controller/arm/obstacle/obstacle_types.hpp"

#include <map>
#include <numbers>
#include <stdexcept>
#include <string>

namespace rmcs_core::controller::arm::obstacle {

inline auto make_obstacle_parameter_map(const ObstacleCoordinatesMap& coordinates) {
    using ParameterMap = std::map<std::string, ObstacleConfig>;
    return ParameterMap{
        // 左前能量单元
        {"energy_unit_left_front",
            ObstacleConfig{
                .mesh = "energy_unit",
                .scale = {0.001, 0.001, 0.001},
                .compensation = coordinates.get_pose("energy_unit_compensation"),
                .pose = coordinates.get_pose("energy_unit_left_front_store"),
                .initial_operation = CollisionObjectOperation::ADD,
                .touch_links = {"link_6"},
                .attach_link = "link_6"}},
        // 左后能量单元
        {"energy_unit_left_back",
            ObstacleConfig{
                .mesh = "energy_unit",
                .scale = {0.001, 0.001, 0.001},
                .compensation = coordinates.get_pose("energy_unit_compensation"),
                .pose = coordinates.get_pose("energy_unit_left_back_store"),
                .initial_operation = CollisionObjectOperation::ADD,
                .touch_links = {"link_6"},
                .attach_link = "link_6"}},
        // 右后能量单元
        {"energy_unit_right_back",
            ObstacleConfig{
                .mesh = "energy_unit",
                .scale = {0.001, 0.001, 0.001},
                .compensation = coordinates.get_pose("energy_unit_compensation"),
                .pose = coordinates.get_pose("energy_unit_right_back_store"),
                .initial_operation = CollisionObjectOperation::ADD,
                .touch_links = {"link_6"},
                .attach_link = "link_6"}},
        // 右前能量单元
        {"energy_unit_right_front",
            ObstacleConfig{
                .mesh = "energy_unit",
                .scale = {0.001, 0.001, 0.001},
                .compensation = coordinates.get_pose("energy_unit_compensation"),
                .pose = coordinates.get_pose("energy_unit_right_front_store"),
                .initial_operation = CollisionObjectOperation::ADD,
                .touch_links = {"link_6"},
                .attach_link = "link_6"}},
        // 云台
        {"gimbal",
            ObstacleConfig{
                .mesh = "gimbal",
                .scale = {0.001, 0.001, 0.001},
                .compensation = coordinates.get_pose("gimbal_compensation"),
                .pose = coordinates.get_pose("gimbal"),
                .initial_operation = CollisionObjectOperation::ADD,
                .touch_links = {"link_6"}}},
        // 兑换站
        {"exchange",
            ObstacleConfig{
                .mesh = "exchange",
                .scale = {0.001, 0.001, 0.001},
                .compensation = coordinates.get_pose("exchange_compensation"),
                .pose = {0.238, -0.190, 0.278, -1.809, -0.769, 1.571},
                .initial_operation = CollisionObjectOperation::ADD,
                .touch_links = {"link_6"}}},
        // 格调
        {"pillar",
            ObstacleConfig{
                .mesh = "pillar",
                .scale = {0.001, 0.001, 0.001},
                .compensation = coordinates.get_pose("pillar_compensation"),
                .pose = {0.238, -0.190, 0.278, -1.809, -0.769, 1.571},
                .initial_operation = CollisionObjectOperation::ADD,
                .touch_links = {"link_6"},
                .attach_link = "link_6"}},
        // 矿站
        {"hub",
            ObstacleConfig{
                .mesh = "hub",
                .scale = {0.001, 0.001, 0.001},
                .compensation = coordinates.get_pose("hub_compensation"),
                .pose = {0, 0, 0, 0, 0, 0},
                .initial_operation = CollisionObjectOperation::REMOVE,
                .touch_links = {"link_6"},
                .attach_link = ""}},
    };
}

inline auto make_obstacle_parameter_map() {
    return make_obstacle_parameter_map(ObstacleCoordinatesMap{});
}

inline const auto& obstacle_parameter_map() {
    static const auto parameters = make_obstacle_parameter_map();
    return parameters;
}

inline const ObstacleConfig& get_obstacle_config(const std::string& name) {
    const auto& parameters = obstacle_parameter_map();
    if (const auto entry = parameters.find(name); entry != parameters.end())
        return entry->second;
    throw std::invalid_argument("Unknown obstacle: " + name);
}

} // namespace rmcs_core::controller::arm::obstacle
