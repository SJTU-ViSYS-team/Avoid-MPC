#include "ParameterManager.h"
#include <cmath>
#include <stdexcept>

namespace {
template <typename T>
void ReadParam(const rclcpp::Node::SharedPtr &node, const std::string &name,
               T &value, const T &defaultValue = T()) {
    if (!node->has_parameter(name)) {
        node->declare_parameter<T>(name, defaultValue);
    }
    node->get_parameter(name, value);
}

Eigen::Vector3d ReadDragCoefficients(
    const rclcpp::Node::SharedPtr &node, const std::string &name,
    const std::vector<double> &defaultValues) {
    std::vector<double> values;
    ReadParam(node, name, values, defaultValues);
    const std::string error = name + " must contain 3 finite nonnegative values";
    if (values.size() != 3) {
        throw std::invalid_argument(error);
    }
    Eigen::Vector3d result;
    for (int axis = 0; axis < 3; ++axis) {
        if (!std::isfinite(values[axis]) || values[axis] < 0.0) {
            throw std::invalid_argument(error);
        }
        result[axis] = values[axis];
    }
    return result;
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
}
void ParameterManager::SetupConParam(
    const rclcpp::Node::SharedPtr &nodeHandle) {
    ReadParam(nodeHandle, "mpc_dt", con.dt, 0.0);
    ReadParam(nodeHandle, "mpc_N", con.N, 0);
    if (con.N <= 0 || !std::isfinite(con.dt) || con.dt <= 0.0 ||
        !std::isfinite(con.N * con.dt)) {
        throw std::invalid_argument("mpc_N must be a positive integer and mpc_dt must be finite and positive");
    }
    ReadParam(nodeHandle, "con_dt", con.conDt, 0.02);
    if (!std::isfinite(con.conDt) || con.conDt <= 0.0) {
        throw std::invalid_argument("con_dt must be finite and positive");
    }
    ReadParam(nodeHandle, "mpc_max_iter", con.maxIter, 0);
    const std::vector<std::string> weightsName = {
        "goal_p_x", "goal_p_y", "goal_p_z", "goal_v_x", "goal_v_y",
        "goal_v_z", "goal_a_x", "goal_a_y", "goal_a_z", "path_p_x",
        "path_p_y", "path_p_z", "path_v_x", "path_v_y", "path_v_z",
        "path_a_x", "path_a_y", "path_a_z", "u_a_x",    "u_a_y",
        "u_a_z",
        "collision_cost_weight"};
    con.weights.clear();
    for (const std::string &name : weightsName) {
        double weight = 0.0;
        ReadParam(nodeHandle, name, weight, 0.0);
        con.weights.push_back(weight);
    }
    ReadParam(nodeHandle, "mpc_blocked_delta_p_threshold",
              con.blockedDeltaPThreshold, 0.1);
    if (!std::isfinite(con.blockedDeltaPThreshold) ||
        con.blockedDeltaPThreshold <= 0.0) {
        throw std::invalid_argument(
            "mpc_blocked_delta_p_threshold must be finite and positive");
    }
    const std::vector<std::string> tausName = {"tau_a_x", "tau_a_y",
                                               "tau_a_z"};
    con.taus.clear();
    for (const std::string &name : tausName) {
        double tau = 0.0;
        ReadParam(nodeHandle, name, tau, 0.0);
        con.taus.push_back(tau);
    }
    const std::vector<std::string> gainsName = {"gain_a_x", "gain_a_y",
                                                "gain_a_z"};
    con.gains.clear();
    for (const std::string &name : gainsName) {
        double gain = 0.0;
        ReadParam(nodeHandle, name, gain, 0.0);
        con.gains.push_back(gain);
    }
    ReadParam(nodeHandle, "speed", con.speed, 0.0);
    ReadParam(nodeHandle, "mpc_so", con.soPath, std::string());
    ReadParam(nodeHandle, "a_min_z", con.aMinZ, 0.0);
    ReadParam(nodeHandle, "a_max_z", con.aMaxZ, 0.0);
    ReadParam(nodeHandle, "a_max_xy", con.aMaxXy, 0.0);

    con.rotorDragCoefficients = ReadDragCoefficients(
        nodeHandle, "rotor_drag_coefficients", {0.1, 0.1, 0.1});
    con.rotorDragQuadraticCoefficients = ReadDragCoefficients(
        nodeHandle, "rotor_drag_quadratic_coefficients", {0.0, 0.0, 0.0});

    auto &id = con.identification;
    ReadParam(nodeHandle, "system_identification_enable", id.enabled, false);
    ReadParam(nodeHandle, "system_identification_topic", id.topic,
              std::string("/system_identification/parameters"));
    id.initialDrag = ReadDragCoefficients(nodeHandle, "system_identification_initial_drag",
                                         {0.033, 0.033, 0.033});
    ReadParam(nodeHandle, "system_identification_apply_time_constant", id.applyTimeConstant, 2.0);
    ReadParam(nodeHandle, "system_identification_max_tau_rate", id.maxTauRate, 2.0);
    ReadParam(nodeHandle, "system_identification_max_drag_rate", id.maxDragRate, 0.2);
    for (double value : {id.applyTimeConstant, id.maxTauRate, id.maxDragRate}) {
        if (!std::isfinite(value) || value <= 0.0)
            throw std::invalid_argument("system identification limits must be finite and positive");
    }
    if (id.topic.empty())
        throw std::invalid_argument("system identification topic must not be empty");

    ReadParam(nodeHandle, "decay", con.decay, 0.0);

    ReadParam(nodeHandle, "use_odom_est", con.useOdomEst, false);
    ReadParam(nodeHandle, "only_trust_vel", con.onlyTrustVel, false);

    ReadParam(nodeHandle, "slow_down_kp", con.slowDownKp, 0.0);
    ReadParam(nodeHandle, "slow_down_kd", con.slowDownKd, 0.0);

    ReadParam(nodeHandle, "yaw_time_constant", con.yawTimeConstant, 0.5);
    ReadParam(nodeHandle, "yaw_min_horizontal_speed",
              con.yawMinHorizontalSpeed, 0.1);

    ReadParam(nodeHandle, "depth_cost_encoder_onnx", con.depthCostEncoderPath,
              std::string());
    ReadParam(nodeHandle, "depth_cost_current_encoder_onnx",
              con.depthCostCurrentEncoderPath, std::string());
    ReadParam(nodeHandle, "depth_cost_mlp_onnx", con.depthCostMlpPath,
              std::string());
    ReadParam(nodeHandle, "depth_cost_fov_x_half_tan",
              con.depthCostFovXHalfTan, 1.0);
    ReadParam(nodeHandle, "depth_cost_fov_y_half_tan",
              con.depthCostFovYHalfTan, 0.75);
    ReadParam(nodeHandle, "depth_cost_fov_max_depth", con.depthCostFovMaxDepth,
              24.0);
    ReadParam(nodeHandle, "depth_cost_keyframe_overlap_threshold",
              con.depthCostKeyframeOverlapThreshold, 0.85);
    ReadParam(nodeHandle, "depth_cost_speed_mtp", con.depthCostSpeedMtp, 2.0);
    ReadParam(nodeHandle, "depth_cost_feature_dim", con.depthCostFeatureDim,
              96);
    ReadParam(nodeHandle, "drone_radius", con.droneRadius, 0.3);
    ReadParam(nodeHandle, "inflation_coefficient",
              con.inflationCoefficient, 0.5);
    con.collisionRq =
        con.droneRadius + con.inflationCoefficient + con.speed * con.dt;
    ReadParam(nodeHandle, "depth_cost_intra_op_threads",
              con.depthCostIntraOpThreads, 4);
    RCLCPP_INFO(nodeHandle->get_logger(),
                "\033[95m[MPC]\033[0m Read con config file at %s",
                con.soPath.c_str());
    RCLCPP_INFO(nodeHandle->get_logger(),
                "\033[95m[MPC]\033[0m collision_rq=%.3f "
                "(drone_radius %.3f + inflation_coefficient %.3f + "
                "speed %.3f * mpc_dt %.3f)",
                con.collisionRq, con.droneRadius,
                con.inflationCoefficient, con.speed, con.dt);
}
void ParameterManager::SetupTaskParam(
    const rclcpp::Node::SharedPtr &nodeHandle) {
    ReadParam(nodeHandle, "task", task.task, std::string("forward"));
    ReadParam(nodeHandle, "speed", task.speed, 0.0);
    ReadParam(nodeHandle, "height", task.height, 0.0);
    ReadParam(nodeHandle, "goal_x", task.farestPoint, 0.0);
}
