#include "AvoidanceStateMachine.h"
#include "ParameterManager.h"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cv_bridge/cv_bridge.hpp>
#include <functional>
#include <stdexcept>
#include <utility>

AvoidanceStateMachine::AvoidanceStateMachine(
    const rclcpp::Node::SharedPtr &nodeHandle)
    : mNodeHandle(nodeHandle), mbIsReceiveOdom(false), mTakeoffLandTime(0.0),
      mTakeoffLandZ(0.0), mStatueQuad(0), mStateProcess(INIT),
      mCogFilter(10, 0.8), mVecStateQuad(10), mbHasLatestDepthFeature(false),
      mTimePos(0.0), mQuat(Eigen::Quaterniond::Identity()),
      mPos(Eigen::Vector3d::Zero()), mVel(Eigen::Vector3d::Zero()),
      mAcc(Eigen::Vector3d::Zero()) {
    SetupMPC();
    InitCircleState();
    SetupROS();
    RCLCPP_INFO(mNodeHandle->get_logger(),
                "\033[95m[MPC]\033[0m Init,waiting Odom.");
}

void AvoidanceStateMachine::InitCircleState() {
    Eigen::Vector3d initPos(0, 0, mHeight);
    Eigen::Vector3d goalPos(3, 0, mHeight);
    Eigen::Vector3d dPos = (goalPos - initPos) / mMpcN;
    for (int i = 0; i < mMpcN; i++) {
        Eigen::Vector3d posi = initPos + i * dPos;
        mRefPath.push_back({posi.x(), posi.y(), posi.z(), 0, 0, 0, 0, 0, 0, 0});
    }
    mStateGlobalGoal = {0., 0., mHeight, 0., 0., 0., 0., 0., 0., 0.};
}
void AvoidanceStateMachine::GetInitPath() {
    GetCurStateQuad(mNodeHandle->now().seconds() + mParamDecay);
    Eigen::Vector3d pos;
    std::vector<double> stateGlobalGoal;
    {
        std::lock_guard<std::mutex> lock(mStateMutex);
        pos = mPos;
        stateGlobalGoal = mStateGlobalGoal;
    }
    double goalx = stateGlobalGoal[0];
    double goaly = stateGlobalGoal[1];
    double goalz = stateGlobalGoal[2];
    if (mStrTask == "forward") {
        goalx = mSpeed * mMpcT + pos.x();
        goalx = fmin(goalx, Param::GetTaskParam().farestPoint);
        goaly = 0;
        goalz = mHeight;
    } else if (mStrTask == "global_goal") {
        Eigen::Vector3d goalPos(stateGlobalGoal[0], stateGlobalGoal[1],
                                stateGlobalGoal[2]);
        Eigen::Vector3d lastGoalPos(mRefPath.back()[0], mRefPath.back()[1],
                                    mRefPath.back()[2]);
        Eigen::Vector3d dPos = goalPos - lastGoalPos;
        dPos = dPos.normalized() * std::min(dPos.norm(), mSpeed * mMpcDt);
        goalPos = lastGoalPos + dPos;
        goalx = goalPos[0];
        goaly = goalPos[1];
        goalz = goalPos[2];
    }
    for (int i = 0; i < mMpcN - 1; i++) {
        mRefPath[i] = {
            mRefPath[i + 1][0], mRefPath[i + 1][1], goalz,
            mRefPath[i + 1][3], mRefPath[i + 1][4], mRefPath[i + 1][5],
            mRefPath[i + 1][6], mRefPath[i + 1][7], mRefPath[i + 1][8],
            mRefPath[i + 1][9]};
    }
    mRefPath[mMpcN - 1] = {goalx, goaly, goalz, 0, mSpeed, 0, 0, 0, 0, 0};
}
void AvoidanceStateMachine::SetupMPC() {
    mMpcDt = Param::GetConParam().dt;
    mConDt = Param::GetConParam().conDt;
    mMpcT = Param::GetConParam().T;
    mStrTask = Param::GetTaskParam().task;
    mParamDecay = Param::GetConParam().decay;
    mMpcN = mMpcT / mMpcDt;
    mHighLvlMpc =
        ObstacleAvoidanceMPC(mMpcT, mMpcDt, Param::GetConParam().soPath);
    mHighLvlMpc.SetupWeights(Param::GetConParam().weights);
    mHighLvlMpc.SetupTau(Param::GetConParam().taus);
    mHighLvlMpc.SetupGains(Param::GetConParam().gains);
    mHighLvlMpc.SetDroneAccelLimits(
        Param::GetConParam().aMinZ, Param::GetConParam().aMaxZ,
        Param::GetConParam().aMaxXy, Param::GetConParam().aMaxYawDot);
    mHighLvlMpc.SetDroneRadius(Param::GetConParam().droneRadius);
    mSpeed = Param::GetConParam().speed;
    mParamMPCMaxIter = Param::GetConParam().maxIter;
    mHeight = Param::GetTaskParam().height;

    mParamIsUseOdomEstimate = Param::GetConParam().useOdomEst;
    mParamOnlyTrustVel = Param::GetConParam().onlyTrustVel;
    if (mParamOnlyTrustVel) {
        RCLCPP_INFO(mNodeHandle->get_logger(),
                    "\033[95m[MPC]\033[0m Only trust vel.");
        mHeight = 0.0;
    }
    mParamSlowDownKp = Param::GetConParam().slowDownKp;
    mParamSlowDownKd = Param::GetConParam().slowDownKd;

    const auto &con = Param::GetConParam();
    if (!mDepthCostInference.Initialize(
            con.depthCostCnnPath, con.depthCostMlpPath,
            con.depthCostAdjustmentMlpPath,
            con.depthCostFovXHalfTan, con.depthCostInputSpeedScale)) {
        RCLCPP_FATAL(mNodeHandle->get_logger(),
                     "\033[95m[MPC]\033[0m Failed to initialize depth2cost ONNX models.");
        throw std::runtime_error("failed to initialize depth2cost ONNX models");
    }
}
void AvoidanceStateMachine::SetupROS() {
    using std::placeholders::_1;
    const auto status_qos = rclcpp::QoS(50).best_effort();
    const auto depth_qos = rclcpp::SensorDataQoS();
    mDepthCallbackGroup = mNodeHandle->create_callback_group(
        rclcpp::CallbackGroupType::MutuallyExclusive);
    rclcpp::SubscriptionOptions depth_options;
    depth_options.callback_group = mDepthCallbackGroup;

    mPubCmd = mNodeHandle->create_publisher<quadrotor_msgs::msg::Command>(
        "/bfctrl/cmd", rclcpp::QoS(100));
    mPubTakeoffLand =
        mNodeHandle->create_publisher<quadrotor_msgs::msg::TakeoffLand>(
            "/bfctrl/takeoff_land", rclcpp::QoS(200));
    mPubTrajVis = mNodeHandle->create_publisher<nav_msgs::msg::Path>(
        "Path", rclcpp::QoS(100));
    mSubOdom = mNodeHandle->create_subscription<nav_msgs::msg::Odometry>(
        "/bfctrl/local_odom", status_qos,
        std::bind(&AvoidanceStateMachine::OdomCallback, this, _1));
    mSubIMU = mNodeHandle->create_subscription<sensor_msgs::msg::Imu>(
        "/mavros/imu/data", rclcpp::QoS(50),
        std::bind(&AvoidanceStateMachine::IMUCallback, this, _1));
    mSubGlobalGoal =
        mNodeHandle->create_subscription<geometry_msgs::msg::PointStamped>(
            "global_goal", rclcpp::QoS(50),
            std::bind(&AvoidanceStateMachine::GlobalGoalCallback, this, _1));
    mSubQuadStatue =
        mNodeHandle->create_subscription<quadrotor_msgs::msg::BfctrlStatue>(
            "/bfctrl/statue", status_qos,
            std::bind(&AvoidanceStateMachine::QuadStatueCallback, this, _1));
    mSubDepth = mNodeHandle->create_subscription<sensor_msgs::msg::Image>(
        "/depth", depth_qos,
        std::bind(&AvoidanceStateMachine::DepthCallback, this, _1),
        depth_options);

    mTimer = mNodeHandle->create_wall_timer(
        std::chrono::duration<double>(mConDt),
        std::bind(&AvoidanceStateMachine::Step, this));
}
double AvoidanceStateMachine::GetYawFromPuat(double qw, double qx, double qy,
                                             double qz) {
    double yaw = atan2(2 * (qw * qz + qx * qy),
                       1 - 2 * (qy * qy + qz * qz)); // yaw
    return yaw;
}
void AvoidanceStateMachine::OdomCallback(
    const nav_msgs::msg::Odometry::SharedPtr msg) {
    std::lock_guard<std::mutex> lock(mStateMutex);
    mbIsReceiveOdom = true;
    mTimePos = mNodeHandle->now().seconds();
    if (!mParamOnlyTrustVel) {
        mPos = Eigen::Vector3d(msg->pose.pose.position.x,
                               msg->pose.pose.position.y,
                               msg->pose.pose.position.z);
        mQuat = Eigen::Quaterniond(
            msg->pose.pose.orientation.w, msg->pose.pose.orientation.x,
            msg->pose.pose.orientation.y, msg->pose.pose.orientation.z);

    } else {
        mPos = Eigen::Vector3d::Zero();
    }
    mVel = Eigen::Vector3d(msg->twist.twist.linear.x, msg->twist.twist.linear.y,
                           msg->twist.twist.linear.z);
}

void AvoidanceStateMachine::IMUCallback(
    const sensor_msgs::msg::Imu::ConstSharedPtr msg) {
    std::lock_guard<std::mutex> lock(mStateMutex);
    Eigen::Vector3d accb(msg->linear_acceleration.x, msg->linear_acceleration.y,
                         msg->linear_acceleration.z);
    Eigen::Vector3d accbFiltered = mCogFilter.filter(accb);
    if (mParamIsUseOdomEstimate) {
        double curTime = mNodeHandle->now().seconds();
        double dt = curTime - mTimePos;
        mPos += mVel * dt + 0.5 * mAcc * dt * dt;
        mVel += mAcc * dt;
        mTimePos = curTime;
    }
    if (mParamOnlyTrustVel) {
        mQuat = Eigen::Quaterniond(msg->orientation.w, msg->orientation.x,
                                   msg->orientation.y, msg->orientation.z);
    }
    mAcc =
        mQuat.toRotationMatrix() * accbFiltered - Eigen::Vector3d(0, 0, 9.81);
}
void AvoidanceStateMachine::DepthCallback(
    const sensor_msgs::msg::Image::ConstSharedPtr msg) {
    cv::Mat depthImage;
    try {
        depthImage = cv_bridge::toCvCopy(msg)->image.clone();
    } catch (const cv_bridge::Exception &e) {
        RCLCPP_ERROR(mNodeHandle->get_logger(),
                     "\033[95m[MPC]\033[0m Failed to convert depth image: %s",
                     e.what());
        return;
    }

    Eigen::Matrix4d Twb = Eigen::Matrix4d::Identity();
    {
        std::lock_guard<std::mutex> lock(mStateMutex);
        Twb.block<3, 3>(0, 0) = mQuat.toRotationMatrix();
        Twb.block<3, 1>(0, 3) = mPos;
    }

    std::vector<float> sceneFeatures;
    if (!mDepthCostInference.ExtractSceneFeature(depthImage, sceneFeatures)) {
        RCLCPP_ERROR(mNodeHandle->get_logger(),
                     "\033[95m[MPC]\033[0m Depth CNN inference failed.");
        return;
    }

    {
        std::lock_guard<std::mutex> lock(mDepthFeatureMutex);
        mLatestDepthFeature.sceneFeatures = std::move(sceneFeatures);
        mLatestDepthFeature.Twb = Twb;
        mLatestDepthFeature.stamp = msg->header.stamp;
        mbHasLatestDepthFeature = true;
    }
}
void AvoidanceStateMachine::GlobalGoalCallback(
    const geometry_msgs::msg::PointStamped::ConstSharedPtr msg) {
    std::lock_guard<std::mutex> lock(mStateMutex);
    mStateGlobalGoal[0] = msg->point.x;
    mStateGlobalGoal[1] = msg->point.y;
    mStateGlobalGoal[2] = msg->point.z;
    mStateGlobalGoal[3] = 0.;
}
void AvoidanceStateMachine::QuadStatueCallback(
    const quadrotor_msgs::msg::BfctrlStatue::ConstSharedPtr msg) {
    std::lock_guard<std::mutex> lock(mStateMutex);
    mStatueQuad = msg->status;
}
bool AvoidanceStateMachine::BfctrlNotReciveTakeoffMsg(double curTime) {
    return curTime - mTakeoffLandTime > 5.0;
}
bool AvoidanceStateMachine::BfctrlNotReciveLandMsg(double curTime) {
    Eigen::Vector3d pos;
    {
        std::lock_guard<std::mutex> lock(mStateMutex);
        pos = mPos;
    }
    return curTime - mTakeoffLandTime > 5.0 && pos.z() > 0.3;
}
void AvoidanceStateMachine::GetCurStateQuad(double curTime) {
    Eigen::Vector3d pos;
    Eigen::Vector3d vel;
    Eigen::Vector3d acc;
    Eigen::Quaterniond quat;
    {
        std::lock_guard<std::mutex> lock(mStateMutex);
        double dt = curTime - mTimePos;
        pos = mPos;
        vel = mVel;
        acc = mAcc;
        quat = mQuat;
        if (mParamIsUseOdomEstimate) {
            pos = mPos + mVel * dt + 0.5 * mAcc * dt * dt;
            vel = mVel + mAcc * dt;
        }
    }
    mVecStateQuad[0] = pos.x();
    mVecStateQuad[1] = pos.y();
    mVecStateQuad[2] = pos.z();
    mVecStateQuad[3] =
        GetYawFromPuat(quat.w(), quat.x(), quat.y(), quat.z());
    mVecStateQuad[4] = vel.x();
    mVecStateQuad[5] = vel.y();
    mVecStateQuad[6] = vel.z();
    mVecStateQuad[7] = acc.x();
    mVecStateQuad[8] = acc.y();
    mVecStateQuad[9] = acc.z();
}
bool AvoidanceStateMachine::QueryDepthCostCoefficients(
    std::vector<double> &coefficients, Eigen::Vector3d &depthPosition,
    double &depthYaw) {
    DepthFeatureFrame depthFrame;
    {
        std::lock_guard<std::mutex> lock(mDepthFeatureMutex);
        if (!mbHasLatestDepthFeature) {
            RCLCPP_WARN(mNodeHandle->get_logger(),
                        "\033[95m[MPC]\033[0m No depth feature yet; skip MPC solve.");
            return false;
        }
        depthFrame = mLatestDepthFeature;
    }

    depthPosition = depthFrame.Twb.block<3, 1>(0, 3);
    const Eigen::Matrix3d depthRotation = depthFrame.Twb.block<3, 3>(0, 0);
    depthYaw = std::atan2(depthRotation(1, 0), depthRotation(0, 0));
    std::vector<std::vector<double>> adjustedRefPath;
    if (!mDepthCostInference.QueryWithFeature(
            depthFrame.sceneFeatures, depthFrame.Twb, mRefPath,
            Param::GetConParam().droneRadius, adjustedRefPath,
            coefficients)) {
        RCLCPP_ERROR(mNodeHandle->get_logger(),
                     "\033[95m[MPC]\033[0m Waypoint adjustment or depth cost MLP inference failed.");
        return false;
    }
    mRefPath = std::move(adjustedRefPath);
    mHighLvlMpc.SetInitialWaypoints(mRefPath);
    return true;
}

std::vector<double> AvoidanceStateMachine::GetRefStates(
    const std::vector<double> &coefficients,
    const Eigen::Vector3d &depthPosition, double depthYaw) {
    std::vector<double> vecRefStates = mVecStateQuad;
    for (int i = 0; i < mMpcN; i++) {
        vecRefStates.insert(vecRefStates.end(), mRefPath[i].begin(),
                            mRefPath[i].end());
    }
    vecRefStates.insert(vecRefStates.end(), coefficients.begin(),
                        coefficients.end());
    vecRefStates.push_back(depthPosition.x());
    vecRefStates.push_back(depthPosition.y());
    vecRefStates.push_back(depthPosition.z());
    vecRefStates.push_back(depthYaw);
    std::vector<double> vecTarget = mRefPath.back();
    Eigen::Vector3d pos;
    {
        std::lock_guard<std::mutex> lock(mStateMutex);
        pos = mPos;
    }
    double targetdX = mSpeed * mMpcT - std::max(0., vecTarget[0] - pos.x());
    targetdX = std::max(0., targetdX);
    vecTarget[0] += targetdX;
    vecTarget[1] = 0.;
    vecRefStates.insert(vecRefStates.end(), vecTarget.begin(), vecTarget.end());
    return vecRefStates;
}

void AvoidanceStateMachine::Step() {
    double curTime = mNodeHandle->now().seconds();
    switch (mStateProcess) {
    case INIT: {
        bool isReceiveOdom = false;
        {
            std::lock_guard<std::mutex> lock(mStateMutex);
            isReceiveOdom = mbIsReceiveOdom;
        }
        if (isReceiveOdom) {
            RCLCPP_INFO(mNodeHandle->get_logger(),
                        "\033[95m[MPC]\033[0m Odom received, waiting trigger.");
            mStateProcess = WAIT;
        }
        break;
    }
    case WAIT: {
        uint8_t statueQuad;
        {
            std::lock_guard<std::mutex> lock(mStateMutex);
            statueQuad = mStatueQuad;
        }
        if (statueQuad ==
                quadrotor_msgs::msg::BfctrlStatue::BFCTRL_STATUS_WAITINGCMD ||
            statueQuad == quadrotor_msgs::msg::BfctrlStatue::BFCTRL_STATUS_CMD) {
            RCLCPP_INFO(mNodeHandle->get_logger(),
                        "\033[95m[MPC]\033[0m Triggered, takeoff.");
            mStateProcess = TAKEOFF;
            mTakeoffLandTime = -1;
            mTakeoffLandZ = mHeight;
        }
        break;
    }
    case TAKEOFF: {
        Eigen::Vector3d pos;
        {
            std::lock_guard<std::mutex> lock(mStateMutex);
            pos = mPos;
        }
        if (pos.z() < 0.6 * mHeight) {
            if (BfctrlNotReciveTakeoffMsg(curTime)) {
                mTakeoffLandTime = curTime;
                mTakeoffLandZ = pos.z();
                quadrotor_msgs::msg::TakeoffLand takeoffMsg;
                takeoffMsg.takeoff_height = mHeight - pos.z();
                takeoffMsg.takeoff_land_cmd =
                    quadrotor_msgs::msg::TakeoffLand::TAKEOFF;
                mPubTakeoffLand->publish(takeoffMsg);
            }
        } else {
            RCLCPP_INFO(mNodeHandle->get_logger(),
                        "\033[95m[MPC]\033[0m Reach target height, start task.");
            mStateProcess = TASK;
            rclcpp::sleep_for(std::chrono::seconds(1));
        }
        break;
    }
    case TASK: {
        std::vector<double> u;
        std::vector<std::vector<double>> x0Array;
        GetInitPath();
        bool isSafety = true;
        double decay = mParamDecay;
        for (int iter = 0; iter < mParamMPCMaxIter; iter++) {
            double start = mNodeHandle->now().seconds();
            GetCurStateQuad(start + decay);
            std::vector<double> sdfCoefficients;
            Eigen::Vector3d depthPosition;
            double depthYaw = 0.0;
            if (!QueryDepthCostCoefficients(sdfCoefficients, depthPosition,
                                            depthYaw)) {
                isSafety = false;
                break;
            }
            std::vector<double> vecRefStates =
                GetRefStates(sdfCoefficients, depthPosition, depthYaw);
            mHighLvlMpc.Solve(vecRefStates, u, x0Array, iter == 0);
            for (int i = 0; i < mMpcN; i++) {
                mRefPath[i].clear();
                mRefPath[i].insert(mRefPath[i].end(), x0Array[i].begin(),
                                   x0Array[i].begin() + 10);
            }
            decay = mNodeHandle->now().seconds() - start;
            RCLCPP_INFO(mNodeHandle->get_logger(),
                        "\033[95m[MPC]\033[0m Iter %d, time %.3f s, decay %.3f s.",
                        iter, mNodeHandle->now().seconds() - start, decay);
        }
        if (isSafety) {
            PubCmd(u);
        } else {
            RCLCPP_INFO(mNodeHandle->get_logger(),
                        "\033[95m[MPC]\033[0m Slow down.");
            PubSlowDownCmd();
        }
        if (Param::GetperceptionParam().visualize) {
            PathVisualization(x0Array);
        }
        break;
    }
    case LAND: {
        if (BfctrlNotReciveLandMsg(curTime)) {
            quadrotor_msgs::msg::TakeoffLand msg;
            msg.takeoff_land_cmd = quadrotor_msgs::msg::TakeoffLand::LAND;
            mPubTakeoffLand->publish(msg);
        }
    }
    }
}
void AvoidanceStateMachine::PubCmd(std::vector<double> &u) {
    quadrotor_msgs::msg::Command cmdMsg;
    cmdMsg.header.stamp = mNodeHandle->now();
    cmdMsg.mode = quadrotor_msgs::msg::Command::ACCELERATION_MODE;
    cmdMsg.acceleration.x = u[0];
    cmdMsg.acceleration.y = u[1];
    cmdMsg.acceleration.z = u[2];
    cmdMsg.yaw = 0;
    mPubCmd->publish(cmdMsg);
}
void AvoidanceStateMachine::PubSlowDownCmd() {
    Eigen::Vector3d vel;
    Eigen::Vector3d acc;
    {
        std::lock_guard<std::mutex> lock(mStateMutex);
        vel = mVel;
        acc = mAcc;
    }
    Eigen::Vector3d accSlow = -vel * mParamSlowDownKp -
                              acc * mParamSlowDownKd +
                              Eigen::Vector3d(0, 0, 9.8);
    double ax = std::max(-Param::GetConParam().aMaxXy,
                         std::min(Param::GetConParam().aMaxXy, accSlow.x()));
    double ay = std::max(-Param::GetConParam().aMaxXy,
                         std::min(Param::GetConParam().aMaxXy, accSlow.y()));
    double az = std::max(-Param::GetConParam().aMaxZ,
                         std::min(Param::GetConParam().aMaxZ, accSlow.z()));
    quadrotor_msgs::msg::Command cmdMsg;
    cmdMsg.header.stamp = mNodeHandle->now();
    cmdMsg.mode = quadrotor_msgs::msg::Command::ACCELERATION_MODE;
    cmdMsg.acceleration.x = ax;
    cmdMsg.acceleration.y = ay;
    cmdMsg.acceleration.z = az;
    cmdMsg.yaw = 0;
    mPubCmd->publish(cmdMsg);
}
void AvoidanceStateMachine::PathVisualization(
    const std::vector<std::vector<double>> &x0Array) {
    if (x0Array.empty()) {
        return;
    }
    nav_msgs::msg::Path msg;
    msg.header.stamp = mNodeHandle->now();
    msg.header.frame_id = "world";
    for (const std::vector<double> &point : x0Array) {
        geometry_msgs::msg::PoseStamped curPose;
        curPose.pose.position.x = point[0];
        curPose.pose.position.y = point[1];
        curPose.pose.position.z = point[2];
        curPose.pose.orientation =
            GetQuatFromAcc(point[7], point[8], point[9], point[3]);
        msg.poses.push_back(curPose);
    }
    mPubTrajVis->publish(msg);
}

geometry_msgs::msg::Quaternion
AvoidanceStateMachine::GetQuatFromAcc(double accx, double accy, double accz,
                                      double yaw) {
    Eigen::Vector3d vecAcc(accx, accy, accz + 9.8);
    Eigen::Quaterniond quat;
    Eigen::Vector3d zb_des, yb_des, xb_des, proj_xb_des;
    Eigen::Matrix3d rotmat;
    proj_xb_des << std::cos(yaw), std::sin(yaw), 0.0;
    zb_des = vecAcc / vecAcc.norm();
    yb_des = zb_des.cross(proj_xb_des) / (zb_des.cross(proj_xb_des)).norm();
    xb_des = yb_des.cross(zb_des) / (yb_des.cross(zb_des)).norm();

    rotmat << xb_des(0), yb_des(0), zb_des(0), xb_des(1), yb_des(1), zb_des(1),
        xb_des(2), yb_des(2), zb_des(2);
    quat = Eigen::Quaterniond(rotmat);
    geometry_msgs::msg::Quaternion q;
    q.w = quat.w();
    q.x = quat.x();
    q.y = quat.y();
    q.z = quat.z();
    return q;
}
