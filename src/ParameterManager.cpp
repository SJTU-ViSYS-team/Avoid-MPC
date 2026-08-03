#include "ParameterManager.h"

namespace {
template <typename T>
void ReadParam(const rclcpp::Node::SharedPtr &node, const std::string &name,
               T &value, const T &defaultValue = T()) {
    if (!node->has_parameter(name)) {
        node->declare_parameter<T>(name, defaultValue);
    }
    node->get_parameter(name, value);
}
} // namespace

ParameterManager::ParameterManager() : isInit(false) {
}
void ParameterManager::init(const rclcpp::Node::SharedPtr &nodeHandle) {
    SetupPerceptionParam(nodeHandle);
    SetupConParam(nodeHandle);
    SetupTaskParam(nodeHandle);
    isInit = true;
}
void ParameterManager::SetupPerceptionParam(
    const rclcpp::Node::SharedPtr &nodeHandle) {
    ReadParam(nodeHandle, "visualize", perception.visualize, false);
    std::vector<double> matTbc;
    RCLCPP_INFO(nodeHandle->get_logger(), "Read Tbc");
    ReadParam(nodeHandle, "T_b_c", matTbc, std::vector<double>());
    if (matTbc.size() != 16) {
        RCLCPP_ERROR(nodeHandle->get_logger(),
                     "[MPC] T_b_c should contain 16 numeric values.");
        perception.Tbc = Eigen::Matrix4d::Identity();
        return;
    }
    perception.Tbc = Eigen::Matrix4d::Zero();
    for (int i = 0; i < 4; i++) {
        for (int j = 0; j < 4; j++) {
            perception.Tbc(i, j) = matTbc[i * 4 + j];
        }
    }
    ReadParam(nodeHandle, "fx", perception.fx, 0.0);
    ReadParam(nodeHandle, "fy", perception.fy, 0.0);
    ReadParam(nodeHandle, "cx", perception.cx, 0.0);
    ReadParam(nodeHandle, "cy", perception.cy, 0.0);
    ReadParam(nodeHandle, "pixel2meter", perception.pixel2Meter, 1.0);
    ReadParam(nodeHandle, "depth_max", perception.depthMax, 0.0);
    ReadParam(nodeHandle, "depth_min", perception.depthMin, 0.0);
    ReadParam(nodeHandle, "resize_scale", perception.resizeScale, 1.0);
    ReadParam(nodeHandle, "keyframe_th_dist", perception.keyframeDistanceTh,
              0.0);
    ReadParam(nodeHandle, "keyframe_th_count", perception.keyframeCountTh, 0);
    ReadParam(nodeHandle, "max_frame_count", perception.maxFrameCount, 0);
}
void ParameterManager::SetupConParam(
    const rclcpp::Node::SharedPtr &nodeHandle) {
    ReadParam(nodeHandle, "mpc_dt", con.dt, 0.0);
    ReadParam(nodeHandle, "mpc_T", con.T, 0.0);
    ReadParam(nodeHandle, "con_dt", con.conDt, 0.0);
    ReadParam(nodeHandle, "mpc_max_iter", con.maxIter, 0);
    ReadParam(nodeHandle, "nearest_point_num", con.nearestPointSum, 0);
    const std::vector<std::string> weightsName = {
        "goal_p_x", "goal_p_y", "goal_p_z", "goal_yaw",  "goal_v_x",
        "goal_v_y", "goal_v_z", "goal_a_x", "goal_a_y",  "goal_a_z",
        "path_p_x", "path_p_y", "path_p_z", "path_yaw",  "path_v_x",
        "path_v_y", "path_v_z", "path_a_x", "path_a_y",  "path_a_z",
        "u_a_x",    "u_a_y",    "u_a_z",    "u_yaw_dot", "collide_lambda"};
    con.weights.clear();
    for (const std::string &name : weightsName) {
        double weight = 0.0;
        ReadParam(nodeHandle, name, weight, 0.0);
        con.weights.push_back(weight);
    }
    const std::vector<std::string> tausName = {"tau_a_x", "tau_a_y", "tau_a_z",
                                               "tau_yaw_dot"};
    con.taus.clear();
    for (const std::string &name : tausName) {
        double tau = 0.0;
        ReadParam(nodeHandle, name, tau, 0.0);
        con.taus.push_back(tau);
    }
    const std::vector<std::string> gainsName = {"gain_a_x", "gain_a_y",
                                                "gain_a_z", "gain_yaw_dot"};
    con.gains.clear();
    for (const std::string &name : gainsName) {
        double gain = 0.0;
        ReadParam(nodeHandle, name, gain, 0.0);
        con.gains.push_back(gain);
    }
    ReadParam(nodeHandle, "speed", con.speed, 0.0);
    ReadParam(nodeHandle, "mpc_so", con.soPath, std::string());
    ReadParam(nodeHandle, "drone_radius", con.droneRadius, 0.0);
    ReadParam(nodeHandle, "safety_distance", con.safetyDistance, 0.0);
    ReadParam(nodeHandle, "a_min_z", con.aMinZ, 0.0);
    ReadParam(nodeHandle, "a_max_z", con.aMaxZ, 0.0);
    ReadParam(nodeHandle, "a_max_xy", con.aMaxXy, 0.0);
    ReadParam(nodeHandle, "a_max_yaw_dot", con.aMaxYawDot, 0.0);

    ReadParam(nodeHandle, "decay", con.decay, 0.0);

    ReadParam(nodeHandle, "use_odom_est", con.useOdomEst, false);
    ReadParam(nodeHandle, "only_trust_vel", con.onlyTrustVel, false);

    ReadParam(nodeHandle, "slow_down_kp", con.slowDownKp, 0.0);
    ReadParam(nodeHandle, "slow_down_kd", con.slowDownKd, 0.0);
    RCLCPP_INFO(nodeHandle->get_logger(),
                "\033[95m[MPC]\033[0m Read con config file at %s",
                con.soPath.c_str());
}
void ParameterManager::SetupTaskParam(
    const rclcpp::Node::SharedPtr &nodeHandle) {
    ReadParam(nodeHandle, "task", task.task, std::string("forward"));
    ReadParam(nodeHandle, "speed", task.speed, 0.0);
    ReadParam(nodeHandle, "height", task.height, 0.0);
    ReadParam(nodeHandle, "goal_x", task.farestPoint, 0.0);
}
