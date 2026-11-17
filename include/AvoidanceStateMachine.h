#ifndef AVOIDANCE_STATE_MACHINE_H
#define AVOIDANCE_STATE_MACHINE_H
#include "AcadosMpc.h"
#include "COGFilter.h"
#include "DepthCostInference.h"
#include "HorizonFrame.h"
#include "MpcBlockageRecovery.h"
#include "VelocityYawController.h"
#include <avoid_mpc/msg/dynamics_parameters.hpp>
#include <atomic>
#include <array>
#include <condition_variable>
#include <cstdint>
#include <Eigen/Geometry>
#include <geometry_msgs/msg/point.hpp>
#include <geometry_msgs/msg/point_stamped.hpp>
#include <geometry_msgs/msg/quaternion.hpp>
#include <memory>
#include <mutex>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <opencv2/core.hpp>
#include <optional>
#include <quadrotor_msgs/msg/bfctrl_statue.hpp>
#include <quadrotor_msgs/msg/command.hpp>
#include <quadrotor_msgs/msg/takeoff_land.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <thread>
#include <trajectory_msgs/msg/multi_dof_joint_trajectory.hpp>
class AvoidanceStateMachine {
private:
    enum ProcessState {
        INIT = 0u,
        WAIT = 1u,
        TAKEOFF = 2u,
        TASK = 3u,
        LAND = 4u
    };
public:
    AvoidanceStateMachine(const rclcpp::Node::SharedPtr &nodeHandle);
    ~AvoidanceStateMachine();

private:
    inline void InitCircleState();
    inline void GetInitPath();
    void SetupMPC();
    void ReferenceCallback(trajectory_msgs::msg::MultiDOFJointTrajectory::ConstSharedPtr msg);
    bool UpdateReference(double time);
    void SetupROS();
    void OdomCallback(const nav_msgs::msg::Odometry::SharedPtr msg);
    void IMUCallback(const sensor_msgs::msg::Imu::ConstSharedPtr msg);
    void DepthCallback(const sensor_msgs::msg::Image::ConstSharedPtr msg);
    void DepthEncoderLoop();
    void ResetDepthEncoderState();
    void GlobalGoalCallback(
        const geometry_msgs::msg::PointStamped::ConstSharedPtr msg);
    void QuadStatueCallback(
        const quadrotor_msgs::msg::BfctrlStatue::ConstSharedPtr msg);

    bool BfctrlNotReciveTakeoffMsg(double curTime);
    bool BfctrlNotReciveLandMsg(double curTime);

    void GetCurStateQuad(double curTime);

    void Step();
    void PubCmd(const std::vector<double> &u,
                const std::vector<double> &nextPredictedState);
    void PubSlowDownCmd();
    double UpdateVelocityYaw(const Eigen::Vector3d &velocity);
    void ApplyIdentifiedDynamics(double curTime);
    void DynamicsCallback(avoid_mpc::msg::DynamicsParameters::ConstSharedPtr msg);
    std::vector<double> ToModelState(const std::vector<double> &state) const;
    void ToPhysicalState(std::vector<double> &state) const;
    bool QueryDepthCostCoefficients(std::vector<double> &coefficients,
                                    Eigen::Matrix4d &horizonTwb);
    std::vector<double> GetRefStates(
        const std::vector<double> &coefficients,
        const HorizonFrame &horizonFrame);
    void TransformMpcResultToWorld(const HorizonFrame &horizonFrame,
                                   std::vector<double> &control,
                                   std::vector<std::vector<double>> &trajectory);

    void PathVisualization(const std::vector<std::vector<double>> &x0Array);
    geometry_msgs::msg::Quaternion GetQuatFromAcc(double accx, double accy,
                                                  double accz);

private:
    rclcpp::Node::SharedPtr mNodeHandle;
    double mMpcDt;
    double mConDt;
    double mMpcT;
    int mMpcN;
    double mParamDecay;
    std::string mStrTask;
    bool mbIsReceiveOdom;
    double mTakeoffLandTime;
    double mTakeoffLandZ;

    int mParamMPCMaxIter;

    bool mParamIsUseOdomEstimate;
    bool mParamOnlyTrustVel;
    double mParamSlowDownKp;
    double mParamSlowDownKd;
    VelocityYawController mYawController;

    double mSpeed;
    double mHeight;
    uint8_t mStatueQuad;
    ProcessState mStateProcess;

    std::unique_ptr<AcadosMpc> mHighLvlMpc;
    MpcBlockageRecovery mBlockageRecovery;
    DepthCostInference mDepthCostInference;

    COGFilter mCogFilter;
    std::vector<double> mAppliedTaus;
    Eigen::Vector3d mAppliedDrag = Eigen::Vector3d::Zero();
    std::array<double, 3> mTargetTaus{};
    Eigen::Vector3d mTargetDrag = Eigen::Vector3d::Zero();
    bool mHasIdentifiedDynamics = false;
    double mLastDynamicsApplyTime = -1.0;
    rclcpp::Subscription<avoid_mpc::msg::DynamicsParameters>::SharedPtr mSubDynamics;

    rclcpp::Publisher<quadrotor_msgs::msg::Command>::SharedPtr mPubCmd;
    rclcpp::Publisher<quadrotor_msgs::msg::TakeoffLand>::SharedPtr
        mPubTakeoffLand;
    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr mPubTrajVis;

    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr mSubOdom;
    rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr mSubDepth;
    rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr mSubIMU;
    rclcpp::Subscription<geometry_msgs::msg::PointStamped>::SharedPtr
        mSubGlobalGoal;
    rclcpp::Subscription<quadrotor_msgs::msg::BfctrlStatue>::SharedPtr
        mSubQuadStatue;
    rclcpp::TimerBase::SharedPtr mTimer;
    rclcpp::CallbackGroup::SharedPtr mDepthCallbackGroup;

    struct DepthFeatureFrame {
        std::vector<float> sceneKeys;
        std::vector<float> sceneValues;
        Eigen::Matrix4d sceneTwb = Eigen::Matrix4d::Identity();
        Eigen::Matrix4d referenceTwb = Eigen::Matrix4d::Identity();
        rclcpp::Time stamp;
    };

    struct PendingDepthFrame {
        cv::Mat depthImage;
        Eigen::Matrix4d Twb = Eigen::Matrix4d::Identity();
        rclcpp::Time stamp;
        std::uint64_t generation = 0;
    };

    std::vector<double> mVecStateQuad;
    std::vector<double> mStateGlobalGoal;

    std::vector<std::vector<double>> mRefPath;
    std::vector<std::vector<double>> mExternalReference;
    double mReferenceTime = -1.0;
    double mReferenceTimeout = 0.5;
    rclcpp::Subscription<trajectory_msgs::msg::MultiDOFJointTrajectory>::SharedPtr mSubReference;
    std::shared_ptr<const DepthFeatureFrame> mLatestDepthFrame;
    std::thread mDepthEncoderThread;
    std::mutex mDepthEncoderMutex;
    std::condition_variable mDepthEncoderCondition;
    std::optional<PendingDepthFrame> mPendingDepthFrame;
    bool mDepthCaptureStarted = false;
    bool mStopDepthEncoder = false;
    std::uint64_t mDepthEncoderGeneration = 0;
    std::mutex mStateMutex;
    double mTimePos;
    Eigen::Quaterniond mQuat;
    Eigen::Vector3d mPos;
    Eigen::Vector3d mVel;
    Eigen::Vector3d mAcc;
};
#endif
