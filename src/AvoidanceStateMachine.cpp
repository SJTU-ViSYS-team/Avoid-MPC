#include "AvoidanceStateMachine.h"
#include "ParameterManager.h"
#include "MpcReference.h"
#include "MpcTerminalReference.h"
#include "RotorDragCompensation.h"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cv_bridge/cv_bridge.hpp>
#include <functional>
#include <iomanip>
#include <sstream>
#include <stdexcept>
#include <utility>

namespace {
constexpr std::size_t kMpcStateDim = 9;
constexpr std::size_t kCollisionCostCoeffDim = 28;
}

AvoidanceStateMachine::AvoidanceStateMachine(
    const rclcpp::Node::SharedPtr &nodeHandle)
    : mNodeHandle(nodeHandle), mbIsReceiveOdom(false), mTakeoffLandTime(0.0),
      mTakeoffLandZ(0.0), mStatueQuad(0), mStateProcess(INIT),
      mCogFilter(10, 0.8), mParamTauFitEnable(false),
      mLastTauStatusTime(-1.0), mLastTauLogTime(-1.0),
      mLastTauReady{{false, false, false}}, mVecStateQuad(kMpcStateDim),
      mTimePos(0.0), mQuat(Eigen::Quaterniond::Identity()),
      mPos(Eigen::Vector3d::Zero()), mVel(Eigen::Vector3d::Zero()),
      mAcc(Eigen::Vector3d::Zero()) {
    SetupMPC();
    InitCircleState();
    SetupROS();
    mDepthEncoderThread =
        std::thread(&AvoidanceStateMachine::DepthEncoderLoop, this);
    RCLCPP_INFO(mNodeHandle->get_logger(),
                "\033[95m[MPC]\033[0m Init,waiting Odom.");
}

AvoidanceStateMachine::~AvoidanceStateMachine() {
    {
        std::lock_guard<std::mutex> lock(mDepthEncoderMutex);
        mStopDepthEncoder = true;
        mPendingDepthFrame.reset();
    }
    mDepthEncoderCondition.notify_one();
    if (mDepthEncoderThread.joinable()) {
        mDepthEncoderThread.join();
    }
}

void AvoidanceStateMachine::InitCircleState() {
    Eigen::Vector3d initPos(0, 0, mHeight);
    Eigen::Vector3d goalPos(3, 0, mHeight);
    Eigen::Vector3d dPos = (goalPos - initPos) / mMpcN;
    for (int i = 0; i < mMpcN; i++) {
        Eigen::Vector3d posi = initPos + i * dPos;
        mRefPath.push_back(
            {posi.x(), posi.y(), posi.z(), 0, 0, 0, 0, 0, 0});
    }
    mStateGlobalGoal = {0., 0., mHeight, 0., 0., 0., 0., 0., 0.};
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
            mRefPath[i + 1][6], mRefPath[i + 1][7], mRefPath[i + 1][8]};
    }
    mRefPath[mMpcN - 1] = {goalx, goaly, goalz, mSpeed, 0, 0, 0, 0, 0};
}
void AvoidanceStateMachine::SetupMPC() {
    const auto &con = Param::GetConParam();
    mMpcDt = con.dt;
    mConDt = con.conDt;
    mMpcT = con.N * con.dt;
    mStrTask = Param::GetTaskParam().task;
    mParamDecay = Param::GetConParam().decay;
    mMpcN = con.N;
    mHighLvlMpc =
        std::make_unique<AcadosMpc>(mMpcN, mMpcDt, con.soPath);
    mBlockageRecovery.Configure(con.weights, con.blockedDeltaPThreshold);
    mHighLvlMpc->SetupWeights(mBlockageRecovery.Weights());
    mHighLvlMpc->SetupTau(con.taus);
    mHighLvlMpc->SetupGains(con.gains);
    mHighLvlMpc->SetDroneAccelLimits(
        Param::GetConParam().aMinZ, Param::GetConParam().aMaxZ,
        Param::GetConParam().aMaxXy);
    RCLCPP_INFO(mNodeHandle->get_logger(),
                "\033[95m[MPC]\033[0m Loaded acados solver at %s.",
                con.soPath.c_str());
    RCLCPP_INFO(mNodeHandle->get_logger(),
                "[MPC] Prediction N=%d dt=%.6f s horizon=%.6f s.",
                mMpcN, mMpcDt, mMpcT);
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
    mYawController.Configure(con.yawTimeConstant,
                             con.yawMinHorizontalSpeed);

    mAppliedTaus = con.taus;
    OnlineTauEstimator::Config tauConfig;
    tauConfig.enabled = con.tauFitEnable;
    tauConfig.commandDelay = con.tauFitCommandDelay;
    tauConfig.tauMin = con.tauFitMin;
    tauConfig.tauMax = con.tauFitMax;
    tauConfig.forgettingFactor = con.tauFitForgettingFactor;
    tauConfig.minExcitation = con.tauFitMinExcitation;
    tauConfig.warmupSamples =
        static_cast<std::size_t>(std::max(1, con.tauFitWarmupSamples));
    tauConfig.applyTimeConstant = con.tauFitApplyTimeConstant;
    tauConfig.maxApplyRate = con.tauFitMaxApplyRate;
    mParamTauFitEnable = con.tauFitEnable;
    mTauEstimator.Configure(tauConfig,
                            {{con.taus[0], con.taus[1], con.taus[2]}});
    RCLCPP_INFO(mNodeHandle->get_logger(),
                "\033[95m[MPC]\033[0m Online tau fitting is %s.",
                mParamTauFitEnable ? "enabled" : "disabled");

    if (!mDepthCostInference.Initialize(
            con.depthCostEncoderPath, con.depthCostMlpPath,
            Param::GetperceptionParam().Tbc,
            con.depthCostFovXHalfTan, con.depthCostFovYHalfTan,
            con.depthCostFovMaxDepth,
            con.depthCostKeyframeOverlapThreshold,
            con.depthCostSpeedMtp,
            con.speed,
            con.collisionRq, con.depthCostFeatureDim,
            con.depthCostIntraOpThreads,
            con.depthCostCurrentEncoderPath)) {
        RCLCPP_FATAL(mNodeHandle->get_logger(),
                     "\033[95m[MPC]\033[0m Failed to initialize depth2cost ONNX models.");
        throw std::runtime_error("failed to initialize depth2cost ONNX models");
    }
    RCLCPP_INFO(mNodeHandle->get_logger(),
                "\033[95m[MPC]\033[0m Frame temporal encoder ONNX is %s.",
                "enabled");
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
    mPubTauFitStatus =
        mNodeHandle->create_publisher<diagnostic_msgs::msg::DiagnosticArray>(
            "/avoid_mpc/tau_fit/status", rclcpp::QoS(10));
    mSubOdom = mNodeHandle->create_subscription<nav_msgs::msg::Odometry>(
        "/bfctrl/local_odom", status_qos,
        std::bind(&AvoidanceStateMachine::OdomCallback, this, _1));
    mSubIMU = mNodeHandle->create_subscription<sensor_msgs::msg::Imu>(
        "/mavros/imu/data", rclcpp::QoS(50).best_effort(),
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

    if (mStrTask == "reference") {
        if (!mNodeHandle->has_parameter("reference_topic")) {
            mNodeHandle->declare_parameter<std::string>(
                "reference_topic", "/mpc/reference");
        }
        if (!mNodeHandle->has_parameter("reference_timeout")) {
            mNodeHandle->declare_parameter<double>("reference_timeout", 0.5);
        }
        mReferenceTimeout = mNodeHandle->get_parameter("reference_timeout").as_double();
        if (!std::isfinite(mReferenceTimeout) || mReferenceTimeout <= 0)
            throw std::invalid_argument("reference_timeout must be finite and positive");
        const auto topic = mNodeHandle->get_parameter("reference_topic").as_string();
        mSubReference = mNodeHandle->create_subscription<trajectory_msgs::msg::MultiDOFJointTrajectory>(
            topic, rclcpp::QoS(1),
            std::bind(&AvoidanceStateMachine::ReferenceCallback, this, _1));
    }
    mTimer = mNodeHandle->create_wall_timer(
        std::chrono::duration<double>(mConDt),
        std::bind(&AvoidanceStateMachine::Step, this));
}

void AvoidanceStateMachine::ReferenceCallback(
    trajectory_msgs::msg::MultiDOFJointTrajectory::ConstSharedPtr msg) {
    auto states = ParseMpcReference(*msg, mMpcN, mMpcDt);
    if (!states) {
        RCLCPP_WARN(mNodeHandle->get_logger(), "Rejected invalid MPC reference; expected N world-frame P/V/A stages with MPC sample spacing");
        return;
    }
    std::lock_guard<std::mutex> lock(mStateMutex);
    mExternalReference = std::move(*states);
    mReferenceTime = mNodeHandle->now().seconds();
}

bool AvoidanceStateMachine::UpdateReference(double time) {
    std::lock_guard<std::mutex> lock(mStateMutex);
    const double age = time - mReferenceTime;
    if (mExternalReference.empty() || age < 0 || age > mReferenceTimeout) return false;
    mRefPath = mExternalReference;
    return true;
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
    const double sampleTime = mNodeHandle->now().seconds();
    Eigen::Vector3d worldAcceleration;
    {
        std::lock_guard<std::mutex> lock(mStateMutex);
        Eigen::Vector3d accb(msg->linear_acceleration.x,
                             msg->linear_acceleration.y,
                             msg->linear_acceleration.z);
        Eigen::Vector3d accbFiltered = mCogFilter.filter(accb);
        if (mParamIsUseOdomEstimate) {
            double dt = sampleTime - mTimePos;
            mPos += mVel * dt + 0.5 * mAcc * dt * dt;
            mVel += mAcc * dt;
            mTimePos = sampleTime;
        }
        if (mParamOnlyTrustVel) {
            mQuat = Eigen::Quaterniond(msg->orientation.w,
                                       msg->orientation.x,
                                       msg->orientation.y,
                                       msg->orientation.z);
        }
        mAcc = mQuat.toRotationMatrix() * accbFiltered -
               Eigen::Vector3d(0, 0, 9.81);
        worldAcceleration = mAcc;
    }
    mTauEstimator.AddAccelerationSample(sampleTime, worldAcceleration);
}
void AvoidanceStateMachine::DepthCallback(
    const sensor_msgs::msg::Image::ConstSharedPtr msg) {
    cv_bridge::CvImageConstPtr cvImage;
    try {
        cvImage = cv_bridge::toCvShare(msg);
    } catch (const cv_bridge::Exception &e) {
        RCLCPP_ERROR(mNodeHandle->get_logger(),
                     "\033[95m[MPC]\033[0m Failed to convert depth image: %s",
                     e.what());
        return;
    }
    const cv::Mat &depthImage = cvImage->image;

    Eigen::Matrix4d Twb = Eigen::Matrix4d::Identity();
    bool takingOffOrAirborne = false;
    {
        std::lock_guard<std::mutex> lock(mStateMutex);
        if (!mbIsReceiveOdom) {
            return;
        }
        Twb.block<3, 3>(0, 0) = mQuat.toRotationMatrix();
        Twb.block<3, 1>(0, 3) = mPos;
        takingOffOrAirborne = mVel.z() > 0.1 || mPos.z() >= 0.6 * mHeight;
    }

    PendingDepthFrame pending;
    // cv_bridge shares the ROS message storage, so the worker needs its own
    // small 64x48 image after this callback returns.
    pending.depthImage = depthImage.clone();
    pending.Twb = Twb;
    pending.stamp = msg->header.stamp;
    {
        std::lock_guard<std::mutex> lock(mDepthEncoderMutex);
        if (mStopDepthEncoder) {
            return;
        }
        if (!mDepthCaptureStarted) {
            // Do not fill the initial ten-frame queue with duplicates while
            // bfctrl waits on the ground. Airborne starts can capture at once.
            if (!takingOffOrAirborne) {
                return;
            }
            mDepthCaptureStarted = true;
            RCLCPP_INFO(mNodeHandle->get_logger(),
                        "[MPC] Starting takeoff depth keyframes at z=%.3f m.",
                        Twb(2, 3));
        }
        pending.generation = mDepthEncoderGeneration;
        // A slow encoder must not build latency by processing stale images.
        mPendingDepthFrame = std::move(pending);
    }
    mDepthEncoderCondition.notify_one();
}

void AvoidanceStateMachine::DepthEncoderLoop() {
    while (true) {
        PendingDepthFrame pending;
        {
            std::unique_lock<std::mutex> lock(mDepthEncoderMutex);
            mDepthEncoderCondition.wait(lock, [this] {
                return mStopDepthEncoder || mPendingDepthFrame.has_value();
            });
            if (mStopDepthEncoder) {
                return;
            }
            pending = std::move(*mPendingDepthFrame);
            mPendingDepthFrame.reset();
        }

        auto frame = std::make_shared<DepthFeatureFrame>();
        if (!mDepthCostInference.ExtractTemporalFeatures(
                pending.depthImage, pending.Twb, frame->sceneKeys,
                frame->sceneValues, frame->sceneTwb, &frame->referenceTwb)) {
            if (mDepthCostInference.HasFullTemporalWindow()) {
                RCLCPP_ERROR(
                    mNodeHandle->get_logger(),
                    "\033[95m[MPC]\033[0m Depth ViT KV inference failed.");
            } else {
                RCLCPP_DEBUG(
                    mNodeHandle->get_logger(),
                    "\033[95m[MPC]\033[0m Warming up depth ViT window: "
                    "waypoint query disabled until 10 keyframes are available.");
            }
            continue;
        }
        frame->stamp = pending.stamp;

        std::shared_ptr<const DepthFeatureFrame> publishedFrame = frame;
        {
            std::lock_guard<std::mutex> lock(mDepthEncoderMutex);
            if (mStopDepthEncoder ||
                pending.generation != mDepthEncoderGeneration) {
                continue;
            }
            std::atomic_store_explicit(
                &mLatestDepthFrame, std::move(publishedFrame),
                std::memory_order_release);
        }
        RCLCPP_DEBUG(mNodeHandle->get_logger(),
                     "\033[95m[MPC]\033[0m Updated cacheable depth KV: "
                     "history ages [9, 6, 4, 2], newest keyframe reference, "
                     "and current frame.");
    }
}

void AvoidanceStateMachine::ResetDepthEncoderState() {
    // Holding the queue mutex prevents the worker from starting a new frame
    // between the generation change and temporal-state reset. An in-flight
    // old-generation result is discarded when it reaches the publish step.
    std::lock_guard<std::mutex> lock(mDepthEncoderMutex);
    ++mDepthEncoderGeneration;
    mDepthCaptureStarted = false;
    mPendingDepthFrame.reset();
    std::atomic_store_explicit(
        &mLatestDepthFrame, std::shared_ptr<const DepthFeatureFrame>{},
        std::memory_order_release);
    mDepthCostInference.ResetTemporalState();
}
void AvoidanceStateMachine::GlobalGoalCallback(
    const geometry_msgs::msg::PointStamped::ConstSharedPtr msg) {
    std::lock_guard<std::mutex> lock(mStateMutex);
    mStateGlobalGoal[0] = msg->point.x;
    mStateGlobalGoal[1] = msg->point.y;
    mStateGlobalGoal[2] = msg->point.z;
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
    {
        std::lock_guard<std::mutex> lock(mStateMutex);
        double dt = curTime - mTimePos;
        pos = mPos;
        vel = mVel;
        acc = mAcc;
        if (mParamIsUseOdomEstimate) {
            pos = mPos + mVel * dt + 0.5 * mAcc * dt * dt;
            vel = mVel + mAcc * dt;
        }
    }
    mVecStateQuad[0] = pos.x();
    mVecStateQuad[1] = pos.y();
    mVecStateQuad[2] = pos.z();
    mVecStateQuad[3] = vel.x();
    mVecStateQuad[4] = vel.y();
    mVecStateQuad[5] = vel.z();
    mVecStateQuad[6] = acc.x();
    mVecStateQuad[7] = acc.y();
    mVecStateQuad[8] = acc.z();
}
bool AvoidanceStateMachine::QueryDepthCostCoefficients(
    std::vector<double> &coefficients, Eigen::Matrix4d &horizonTwb) {
    const std::shared_ptr<const DepthFeatureFrame> depthFrame =
        std::atomic_load_explicit(&mLatestDepthFrame,
                                  std::memory_order_acquire);
    if (!depthFrame) {
        RCLCPP_WARN(mNodeHandle->get_logger(),
                    "\033[95m[MPC]\033[0m No depth temporal frame yet; skip MPC solve.");
        return false;
    }

    // Query the network in its trained live-frame horizon, then express the
    // polynomial and every MPC input in the KV snapshot's reference horizon.
    horizonTwb = depthFrame->referenceTwb;
    if (!mDepthCostInference.QueryWithFeature(
            depthFrame->sceneKeys, depthFrame->sceneValues,
            depthFrame->sceneTwb,
            mRefPath, coefficients, false, nullptr, &horizonTwb)) {
        RCLCPP_ERROR(mNodeHandle->get_logger(),
                     "\033[95m[MPC]\033[0m Collision-cost ViT query failed for latest frame window.");
        return false;
    }
    const std::size_t expectedCoefficientCount =
        static_cast<std::size_t>(mMpcN) * kCollisionCostCoeffDim;
    if (coefficients.size() != expectedCoefficientCount) {
        RCLCPP_ERROR(mNodeHandle->get_logger(),
                     "\033[95m[MPC]\033[0m Expected %zu collision-cost coefficients, got %zu.",
                     expectedCoefficientCount, coefficients.size());
        return false;
    }
    const HorizonFrame horizonFrame(horizonTwb);
    std::vector<std::vector<double>> horizonRefPath;
    horizonRefPath.reserve(mRefPath.size());
    for (const auto &state : mRefPath) {
        horizonRefPath.push_back(horizonFrame.WorldToHorizonState(state));
    }
    mHighLvlMpc->SetInitialWaypoints(horizonRefPath);
    return true;
}

std::vector<double> AvoidanceStateMachine::GetRefStates(
    const std::vector<double> &coefficients,
    const HorizonFrame &horizonFrame) {
    std::vector<double> vecRefStates =
        horizonFrame.WorldToHorizonState(mVecStateQuad);
    for (int i = 0; i < mMpcN; i++) {
        const std::vector<double> horizonReference =
            horizonFrame.WorldToHorizonState(mRefPath[i]);
        vecRefStates.insert(vecRefStates.end(), horizonReference.begin(),
                            horizonReference.end());
    }
    vecRefStates.insert(vecRefStates.end(), coefficients.begin(),
                        coefficients.end());
    Eigen::Vector3d pos;
    {
        std::lock_guard<std::mutex> lock(mStateMutex);
        pos = mPos;
    }
    const auto vecTarget = MpcTerminalReference(
        mRefPath.back(), mStrTask, mSpeed, mMpcT, pos.x());
    const std::vector<double> horizonTarget =
        horizonFrame.WorldToHorizonState(vecTarget);
    vecRefStates.insert(vecRefStates.end(), horizonTarget.begin(),
                        horizonTarget.end());
    return vecRefStates;
}

void AvoidanceStateMachine::TransformMpcResultToWorld(
    const HorizonFrame &horizonFrame, std::vector<double> &control,
    std::vector<std::vector<double>> &trajectory) {
    if (control.size() >= 3) {
        const Eigen::Vector3d worldControl =
            horizonFrame.HorizonToWorldVector(
                Eigen::Vector3d(control[0], control[1], control[2]));
        control[0] = worldControl.x();
        control[1] = worldControl.y();
        control[2] = worldControl.z();
    }
    for (auto &stage : trajectory) {
        stage = horizonFrame.HorizonToWorldState(stage);
        if (stage.size() >= kMpcStateDim + 3) {
            const Eigen::Vector3d worldControl =
                horizonFrame.HorizonToWorldVector(Eigen::Vector3d(
                    stage[kMpcStateDim], stage[kMpcStateDim + 1],
                    stage[kMpcStateDim + 2]));
            stage[kMpcStateDim] = worldControl.x();
            stage[kMpcStateDim + 1] = worldControl.y();
            stage[kMpcStateDim + 2] = worldControl.z();
        }
    }
}

void AvoidanceStateMachine::Step() {
    double curTime = mNodeHandle->now().seconds();
    if (mStateProcess != TASK) {
        mTauEstimator.SetActive(false, curTime);
        if (mBlockageRecovery.Reset()) {
            mHighLvlMpc->SetupWeights(mBlockageRecovery.Weights());
        }
    }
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
            // Depth callbacks run continuously during INIT/WAIT/TAKEOFF.
            // Preserve that keyframe window and its cached features so the
            // first task query can use the scene observed during ascent.
            RCLCPP_INFO(mNodeHandle->get_logger(),
                        "[MPC] Preserving takeoff depth keyframes; window %s.",
                        std::atomic_load_explicit(&mLatestDepthFrame,
                                                  std::memory_order_acquire)
                            ? "ready" : "warming up");
        }
        break;
    }
    case TASK: {
        // The worker publishes features only after collecting a full keyframe
        // queue and encoding it. Wait without publishing either command path.
        if (!std::atomic_load_explicit(&mLatestDepthFrame,
                                       std::memory_order_acquire)) {
            RCLCPP_DEBUG(mNodeHandle->get_logger(),
                         "\033[95m[MPC]\033[0m Waiting for depth keyframe "
                         "warmup; command publishing disabled.");
            break;
        }
        std::vector<double> u;
        std::vector<std::vector<double>> x0Array;
        std::vector<double> nextPredictedState;
        UpdateOnlineTau(curTime);
        if (mStrTask == "reference" && !UpdateReference(curTime)) {
            PubSlowDownCmd();
            break;
        }
        if (mStrTask != "reference") GetInitPath();
        bool isSafety = true;
        double decay = mParamDecay;
        for (int iter = 0; iter < mParamMPCMaxIter; iter++) {
            double start = mNodeHandle->now().seconds();
            GetCurStateQuad(start + decay);
            std::vector<double> collisionCostCoefficients;
            Eigen::Matrix4d horizonTwb = Eigen::Matrix4d::Identity();
            if (!QueryDepthCostCoefficients(collisionCostCoefficients,
                                            horizonTwb)) {
                isSafety = false;
                break;
            }
            const HorizonFrame horizonFrame(horizonTwb);
            std::vector<double> vecRefStates =
                GetRefStates(collisionCostCoefficients, horizonFrame);
            const double solveObjective =
                mHighLvlMpc->Solve(vecRefStates, u, x0Array, iter == 0);
            if (!std::isfinite(solveObjective)) {
                isSafety = false;
                RCLCPP_WARN(mNodeHandle->get_logger(),
                            "\033[95m[MPC]\033[0m MPC solve failed; see AcadosMpc status diagnostic.");
                break;
            }
            const double deltaP = mHighLvlMpc->GetPredictedPositionDelta();
            if (mBlockageRecovery.Update(deltaP)) {
                // Apply to the next solve, including a subsequent iteration
                // of this control cycle. Never compound the half-weight scale.
                mHighLvlMpc->SetupWeights(mBlockageRecovery.Weights());
                RCLCPP_INFO(mNodeHandle->get_logger(),
                            "[MPC] %s: predicted delta_p=%.3f m, "
                            "collision_cost_weight=%.3f (next solve).",
                            mBlockageRecovery.IsBlocked() ? "Blocked" : "Unblocked",
                            deltaP, mBlockageRecovery.Weights().back());
            }
            // The controller and visualization consume world-frame values;
            // no Horizon-frame solver output escapes this boundary.
            TransformMpcResultToWorld(horizonFrame, u, x0Array);
            nextPredictedState = horizonFrame.HorizonToWorldState(
                mHighLvlMpc->GetNextPredictedState());
            for (int i = 0; mStrTask != "reference" && i < mMpcN; i++) {
                mRefPath[i].clear();
                mRefPath[i].insert(mRefPath[i].end(), x0Array[i].begin(),
                                   x0Array[i].begin() + kMpcStateDim);
            }
            decay = mNodeHandle->now().seconds() - start;
            RCLCPP_INFO(mNodeHandle->get_logger(),
                        "\033[95m[MPC]\033[0m Iter %d, objective %.3f, time %.3f s, decay %.3f s.",
                        iter, solveObjective,
                        mNodeHandle->now().seconds() - start, decay);
        }
        if (isSafety && u.size() == 3 && nextPredictedState.size() >= kMpcStateDim) {
            PubCmd(u, nextPredictedState);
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
    PublishTauFitStatus(curTime);
}
void AvoidanceStateMachine::PubCmd(
    const std::vector<double> &u,
    const std::vector<double> &nextPredictedState) {
    Eigen::Vector3d vel;
    {
        std::lock_guard<std::mutex> lock(mStateMutex);
        vel = mVel;
    }
    quadrotor_msgs::msg::Command cmdMsg;
    cmdMsg.header.stamp = mNodeHandle->now();
    cmdMsg.mode = quadrotor_msgs::msg::Command::ACCELERATION_MODE;
    cmdMsg.yaw = UpdateVelocityYaw(vel);
    const Eigen::Vector3d compensation = PredictRotorDragCompensation(
        Eigen::Vector3d(nextPredictedState[6], nextPredictedState[7],
                        nextPredictedState[8]),
        Eigen::Vector3d(nextPredictedState[3], nextPredictedState[4],
                        nextPredictedState[5]),
        cmdMsg.yaw, Param::GetConParam().rotorDragCoefficients,
        Param::GetConParam().rotorDragQuadraticCoefficients);
    const Eigen::Vector3d acceleration =
        Eigen::Vector3d(u[0], u[1], u[2]) + compensation;
    cmdMsg.acceleration.x = acceleration.x();
    cmdMsg.acceleration.y = acceleration.y();
    cmdMsg.acceleration.z = acceleration.z();
    mPubCmd->publish(cmdMsg);
    const double commandTime = rclcpp::Time(cmdMsg.header.stamp).seconds();
    mTauEstimator.SetActive(true, commandTime);
    mTauEstimator.RecordCommand(commandTime, acceleration);
}
void AvoidanceStateMachine::PubSlowDownCmd() {
    mTauEstimator.SetActive(false, mNodeHandle->now().seconds());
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
    cmdMsg.yaw = UpdateVelocityYaw(vel);
    mPubCmd->publish(cmdMsg);
}
double AvoidanceStateMachine::UpdateVelocityYaw(
    const Eigen::Vector3d &velocity) {
    Eigen::Quaterniond quat;
    {
        std::lock_guard<std::mutex> lock(mStateMutex);
        quat = mQuat;
    }
    const Eigen::Vector3d bodyXAxis = quat.toRotationMatrix().col(0);
    return mYawController.Update(bodyXAxis, velocity, mConDt);
}
void AvoidanceStateMachine::UpdateOnlineTau(double curTime) {
    if (!mParamTauFitEnable || mAppliedTaus.size() < 3) {
        return;
    }
    const auto applied = mTauEstimator.UpdateAppliedTau(curTime);
    for (std::size_t axis = 0; axis < OnlineTauEstimator::kAxisCount;
         ++axis) {
        mAppliedTaus[axis] = applied[axis];
    }
    mHighLvlMpc->SetupTau(mAppliedTaus);
}
void AvoidanceStateMachine::PublishTauFitStatus(double curTime) {
    constexpr double kStatusPeriod = 0.2;
    if (mLastTauStatusTime >= 0.0 && curTime >= mLastTauStatusTime &&
        curTime - mLastTauStatusTime < kStatusPeriod) {
        return;
    }
    mLastTauStatusTime = curTime;

    const auto statuses = mTauEstimator.GetStatus();
    const std::array<const char *, OnlineTauEstimator::kAxisCount> axisNames = {
        {"x", "y", "z"}};
    diagnostic_msgs::msg::DiagnosticArray message;
    message.header.stamp = mNodeHandle->now();

    auto formatDouble = [](double value) {
        std::ostringstream stream;
        stream << std::fixed << std::setprecision(6) << value;
        return stream.str();
    };
    auto addValue = [](diagnostic_msgs::msg::DiagnosticStatus &status,
                       const std::string &key, const std::string &value) {
        diagnostic_msgs::msg::KeyValue item;
        item.key = key;
        item.value = value;
        status.values.push_back(item);
    };

    for (std::size_t axis = 0; axis < OnlineTauEstimator::kAxisCount;
         ++axis) {
        diagnostic_msgs::msg::DiagnosticStatus status;
        status.name = std::string("avoid_mpc/tau_fit/") + axisNames[axis];
        status.hardware_id = "avoid_mpc";
        if (!mParamTauFitEnable) {
            status.level = diagnostic_msgs::msg::DiagnosticStatus::STALE;
            status.message = "disabled";
        } else if (statuses[axis].ready) {
            status.level = diagnostic_msgs::msg::DiagnosticStatus::OK;
            status.message = "ready";
        } else {
            status.level = diagnostic_msgs::msg::DiagnosticStatus::WARN;
            status.message = "collecting";
        }
        addValue(status, "candidate_tau",
                 formatDouble(statuses[axis].candidateTau));
        addValue(status, "applied_tau",
                 formatDouble(statuses[axis].appliedTau));
        addValue(status, "rmse", formatDouble(statuses[axis].rmse));
        addValue(status, "standard_deviation",
                 formatDouble(statuses[axis].standardDeviation));
        addValue(status, "excitation",
                 formatDouble(statuses[axis].excitation));
        addValue(status, "valid_samples",
                 std::to_string(statuses[axis].validSamples));
        addValue(status, "ready", statuses[axis].ready ? "true" : "false");
        message.status.push_back(status);

        if (mParamTauFitEnable &&
            statuses[axis].ready != mLastTauReady[axis]) {
            RCLCPP_INFO(mNodeHandle->get_logger(),
                        "\033[95m[MPC]\033[0m Tau fit axis %s is now %s.",
                        axisNames[axis],
                        statuses[axis].ready ? "ready" : "not ready");
            mLastTauReady[axis] = statuses[axis].ready;
        }
    }
    mPubTauFitStatus->publish(message);

    if (mParamTauFitEnable &&
        (mLastTauLogTime < 0.0 || curTime < mLastTauLogTime ||
         curTime - mLastTauLogTime >= 1.0)) {
        mLastTauLogTime = curTime;
        RCLCPP_INFO(
            mNodeHandle->get_logger(),
            "\033[95m[MPC]\033[0m Tau fit candidate [%.3f %.3f %.3f], "
            "applied [%.3f %.3f %.3f], samples [%zu %zu %zu].",
            statuses[0].candidateTau, statuses[1].candidateTau,
            statuses[2].candidateTau, statuses[0].appliedTau,
            statuses[1].appliedTau, statuses[2].appliedTau,
            statuses[0].validSamples, statuses[1].validSamples,
            statuses[2].validSamples);
    }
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
            GetQuatFromAcc(point[6], point[7], point[8]);
        msg.poses.push_back(curPose);
    }
    mPubTrajVis->publish(msg);
}

geometry_msgs::msg::Quaternion
AvoidanceStateMachine::GetQuatFromAcc(double accx, double accy, double accz) {
    Eigen::Vector3d vecAcc(accx, accy, accz + 9.8);
    Eigen::Quaterniond quat;
    Eigen::Vector3d zb_des, yb_des, xb_des, proj_xb_des;
    Eigen::Matrix3d rotmat;
    proj_xb_des = Eigen::Vector3d::UnitX();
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
