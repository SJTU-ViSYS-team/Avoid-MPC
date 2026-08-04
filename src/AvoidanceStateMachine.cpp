#include "AvoidanceStateMachine.h"
#include "ParameterManager.h"
#include <algorithm>
#include <chrono>
#include <cv_bridge/cv_bridge.hpp>
#include <functional>
#include <stdexcept>

AvoidanceStateMachine::AvoidanceStateMachine(
    const rclcpp::Node::SharedPtr &nodeHandle)
    : mNodeHandle(nodeHandle), mVecStateQuad(10), mStateProcess(INIT),
      mbIsReceiveOdom(false), mCogFilter(10, 0.8), mbHasLatestDepth(false) {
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
    double goalx = mStateGlobalGoal[0];
    double goaly = mStateGlobalGoal[1];
    double goalz = mStateGlobalGoal[2];
    if (mStrTask == "forward") {
        goalx = mSpeed * mMpcT + mPos.x();
        goalx = fmin(goalx, Param::GetTaskParam().farestPoint);
        goaly = 0;
        goalz = mHeight;
    } else if (mStrTask == "global_goal") {
        Eigen::Vector3d goalPos(mStateGlobalGoal[0], mStateGlobalGoal[1],
                                mStateGlobalGoal[2]);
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
            con.depthCostCnnPath, con.depthCostMlpPath, con.depthCostImageWidth,
            con.depthCostImageHeight, con.depthCostSuperResolution,
            con.depthCostMinDepth, con.depthCostMaxDepth,
            con.depthCostFovXHalfTan)) {
        RCLCPP_FATAL(mNodeHandle->get_logger(),
                     "\033[95m[MPC]\033[0m Failed to initialize depth2cost ONNX models.");
        throw std::runtime_error("failed to initialize depth2cost ONNX models");
    }
}
void AvoidanceStateMachine::SetupROS() {
    using std::placeholders::_1;
    const auto status_qos = rclcpp::QoS(50).best_effort();
    const auto depth_qos = rclcpp::SensorDataQoS();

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
        std::bind(&AvoidanceStateMachine::DepthCallback, this, _1));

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
    mLatestDepthImage = cv_bridge::toCvCopy(msg)->image.clone();
    mbHasLatestDepth = true;
}
void AvoidanceStateMachine::GlobalGoalCallback(
    const geometry_msgs::msg::PointStamped::ConstSharedPtr msg) {
    mStateGlobalGoal[0] = msg->point.x;
    mStateGlobalGoal[1] = msg->point.y;
    mStateGlobalGoal[2] = msg->point.z;
    mStateGlobalGoal[3] = 0.;
}
void AvoidanceStateMachine::QuadStatueCallback(
    const quadrotor_msgs::msg::BfctrlStatue::ConstSharedPtr msg) {
    mStatueQuad = msg->status;
}
bool AvoidanceStateMachine::BfctrlNotReciveTakeoffMsg(double curTime) {
    return curTime - mTakeoffLandTime > 5.0;
}
bool AvoidanceStateMachine::BfctrlNotReciveLandMsg(double curTime) {
    return curTime - mTakeoffLandTime > 5.0 && mPos.z() > 0.3;
}
void AvoidanceStateMachine::GetCurStateQuad(double curTime) {
    double dt = curTime - mTimePos;
    Eigen::Vector3d pos = mPos;
    Eigen::Vector3d vel = mVel;
    Eigen::Vector3d acc = mAcc;
    if (mParamIsUseOdomEstimate) {
        pos = mPos + mVel * dt + 0.5 * mAcc * dt * dt;
        vel = mVel + mAcc * dt;
    }
    mVecStateQuad[0] = pos.x();
    mVecStateQuad[1] = pos.y();
    mVecStateQuad[2] = pos.z();
    mVecStateQuad[3] =
        GetYawFromPuat(mQuat.w(), mQuat.x(), mQuat.y(), mQuat.z());
    mVecStateQuad[4] = vel.x();
    mVecStateQuad[5] = vel.y();
    mVecStateQuad[6] = vel.z();
    mVecStateQuad[7] = mAcc.x();
    mVecStateQuad[8] = mAcc.y();
    mVecStateQuad[9] = mAcc.z();
}
bool AvoidanceStateMachine::QueryDepthCostCoefficients(
    std::vector<double> &coefficients) {
    if (!mbHasLatestDepth) {
        RCLCPP_WARN(mNodeHandle->get_logger(),
                    "\033[95m[MPC]\033[0m No depth image yet; skip MPC solve.");
        return false;
    }

    Eigen::Matrix4d Twb = Eigen::Matrix4d::Identity();
    Twb.block<3, 3>(0, 0) = mQuat.toRotationMatrix();
    Twb.block<3, 1>(0, 3) = mPos;
    Eigen::Matrix4d Twc = Twb * Param::GetperceptionParam().Tbc;
    Eigen::Matrix4d Tcw = Twc.inverse();
    if (!mDepthCostInference.Query(mLatestDepthImage, Tcw, mRefPath,
                                   coefficients)) {
        RCLCPP_ERROR(mNodeHandle->get_logger(),
                     "\033[95m[MPC]\033[0m Depth cost inference failed.");
        return false;
    }
    return true;
}

std::vector<double>
AvoidanceStateMachine::GetRefStates(const std::vector<double> &coefficients) {
    std::vector<double> vecRefStates = mVecStateQuad;
    for (int i = 0; i < mMpcN; i++) {
        vecRefStates.insert(vecRefStates.end(), mRefPath[i].begin(),
                            mRefPath[i].end());
    }
    vecRefStates.insert(vecRefStates.end(), coefficients.begin(),
                        coefficients.end());
    std::vector<double> vecTarget = mRefPath.back();
    double targetdX = mSpeed * mMpcT - std::max(0., vecTarget[0] - mPos.x());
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
        if (mbIsReceiveOdom) {
            RCLCPP_INFO(mNodeHandle->get_logger(),
                        "\033[95m[MPC]\033[0m Odom received, waiting trigger.");
            mStateProcess = WAIT;
        }
        break;
    }
    case WAIT: {
        if (mStatueQuad ==
                quadrotor_msgs::msg::BfctrlStatue::BFCTRL_STATUS_WAITINGCMD ||
            mStatueQuad == quadrotor_msgs::msg::BfctrlStatue::BFCTRL_STATUS_CMD) {
            RCLCPP_INFO(mNodeHandle->get_logger(),
                        "\033[95m[MPC]\033[0m Triggered, takeoff.");
            mStateProcess = TAKEOFF;
            mTakeoffLandTime = -1;
            mTakeoffLandZ = mHeight;
        }
        break;
    }
    case TAKEOFF: {
        if (mPos.z() < 0.6 * mHeight) {
            if (BfctrlNotReciveTakeoffMsg(curTime)) {
                mTakeoffLandTime = curTime;
                mTakeoffLandZ = mPos.z();
                quadrotor_msgs::msg::TakeoffLand takeoffMsg;
                takeoffMsg.takeoff_height = mHeight - mPos.z();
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
            if (!QueryDepthCostCoefficients(sdfCoefficients)) {
                isSafety = false;
                break;
            }
            std::vector<double> vecRefStates = GetRefStates(sdfCoefficients);
            mHighLvlMpc.Solve(vecRefStates, u, x0Array, iter == 0);
            for (int i = 0; i < mMpcN; i++) {
                mRefPath[i].clear();
                mRefPath[i].insert(mRefPath[i].end(), x0Array[i].begin(),
                                   x0Array[i].begin() + 10);
            }
            decay = mNodeHandle->now().seconds() - start;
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
    Eigen::Vector3d accSlow = -mVel * mParamSlowDownKp -
                              mAcc * mParamSlowDownKd +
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
