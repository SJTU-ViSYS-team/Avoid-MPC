#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <vector>
#include <rclcpp/duration.hpp>
#include <trajectory_msgs/msg/multi_dof_joint_trajectory.hpp>

inline bool ValidTimedTrajectory(const trajectory_msgs::msg::MultiDOFJointTrajectory &msg) {
    bool valid = msg.header.frame_id == "world" && msg.points.size() >= 2 &&
                 msg.joint_names.size() == 1 && msg.header.stamp.sec >= 0 &&
                 msg.header.stamp.nanosec < 1000000000u;
    double previous = -1;
    for (const auto &point : msg.points) {
        const double t = rclcpp::Duration(point.time_from_start).seconds();
        if (point.transforms.size() != 1 || point.velocities.size() != 1 ||
            point.accelerations.size() != 1 || point.time_from_start.nanosec >= 1000000000u || t < 0 || t <= previous) {
            valid = false;
            break;
        }
        const auto &p = point.transforms[0].translation;
        const auto &v = point.velocities[0].linear;
        const auto &a = point.accelerations[0].linear;
        for (double value : {p.x,p.y,p.z,v.x,v.y,v.z,a.x,a.y,a.z})
            valid = valid && std::isfinite(value);
        previous = t;
    }
    return valid && rclcpp::Duration(msg.points.front().time_from_start).nanoseconds() == 0;
}

// Input must have passed TrajectoryCallback validation; elapsed is nonnegative.
inline std::vector<std::vector<double>> SampleTimedTrajectory(
    const trajectory_msgs::msg::MultiDOFJointTrajectory &trajectory,
    double elapsed, int count, double dt) {
    std::vector<std::vector<double>> result(count, std::vector<double>(9));
    const auto &points = trajectory.points;
    for (int stage=0; stage<count; ++stage) {
        const double t = elapsed + (stage+1)*dt;
        auto upper = std::upper_bound(points.begin(), points.end(), t,
            [](double value, const auto &point) {
                return value < rclcpp::Duration(point.time_from_start).seconds();
            });
        if (upper == points.end()) {
            const auto &p = points.back().transforms[0].translation;
            result[stage] = {p.x,p.y,p.z,0,0,0,0,0,0};
            continue;
        }
        const auto &right = *upper;
        const auto &left = *(upper-1);
        const double t0 = rclcpp::Duration(left.time_from_start).seconds();
        const double h = rclcpp::Duration(right.time_from_start).seconds()-t0;
        const double u = (t-t0)/h;
        const auto &p0 = left.transforms[0].translation;
        const auto &p1 = right.transforms[0].translation;
        const auto &v0 = left.velocities[0].linear;
        const auto &v1 = right.velocities[0].linear;
        const auto &a0 = left.accelerations[0].linear;
        const auto &a1 = right.accelerations[0].linear;
        const std::array<double,9> x0={p0.x,p0.y,p0.z,v0.x,v0.y,v0.z,a0.x,a0.y,a0.z};
        const std::array<double,9> x1={p1.x,p1.y,p1.z,v1.x,v1.y,v1.z,a1.x,a1.y,a1.z};
        // Quintic interpolation preserves position, velocity and acceleration
        // at both samples, so the MPC reference is dynamically consistent.
        for (int axis=0; axis<3; ++axis) {
            const double c0=x0[axis], c1=h*x0[axis+3], c2=h*h*x0[axis+6]/2;
            const double d=x1[axis]-c0-c1-c2;
            const double v=h*x1[axis+3]-c1-2*c2;
            const double a=h*h*x1[axis+6]-2*c2;
            const double c3=10*d-4*v+a/2, c4=-15*d+7*v-a, c5=6*d-3*v+a/2;
            result[stage][axis]=c0+u*(c1+u*(c2+u*(c3+u*(c4+u*c5))));
            result[stage][axis+3]=(c1+u*(2*c2+u*(3*c3+u*(4*c4+u*5*c5))))/h;
            result[stage][axis+6]=(2*c2+u*(6*c3+u*(12*c4+u*20*c5)))/(h*h);
        }
    }
    return result;
}
