#pragma once

#include <cmath>
#include <optional>
#include <utility>
#include <vector>
#include <rclcpp/duration.hpp>
#include <trajectory_msgs/msg/multi_dof_joint_trajectory.hpp>

// Generic, already sampled world-frame P/V/A references. The producer owns
// planning, interpolation and terminal behavior; MPC only consumes N stages.
inline std::optional<std::vector<std::vector<double>>> ParseMpcReference(
    const trajectory_msgs::msg::MultiDOFJointTrajectory &msg, int count, double dt) {
    if (count <= 0 || !std::isfinite(dt) || dt <= 0 ||
        msg.header.frame_id != "world" || msg.joint_names.size() != 1 ||
        msg.points.size() != static_cast<std::size_t>(count)) return std::nullopt;
    std::vector<std::vector<double>> states;
    states.reserve(count);
    for (int i = 0; i < count; ++i) {
        const auto &point = msg.points[i];
        if (point.transforms.size() != 1 || point.velocities.size() != 1 ||
            point.accelerations.size() != 1 ||
            point.time_from_start.nanosec >= 1000000000u ||
            std::abs(rclcpp::Duration(point.time_from_start).seconds() - (i+1)*dt) > 1e-6)
            return std::nullopt;
        const auto &p = point.transforms[0].translation;
        const auto &v = point.velocities[0].linear;
        const auto &a = point.accelerations[0].linear;
        std::vector<double> state{p.x,p.y,p.z,v.x,v.y,v.z,a.x,a.y,a.z};
        for (double value : state) if (!std::isfinite(value)) return std::nullopt;
        states.push_back(std::move(state));
    }
    return states;
}
