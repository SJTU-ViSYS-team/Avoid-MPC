#ifndef AVOIDANCE_STATE_MACHINE_H
#define AVOIDANCE_STATE_MACHINE_H
#include "COGFilter.h"
#include "DepthCostInference.h"
#include "HighLvlMpc.h"
#include "HorizonFrame.h"
#include "OnlineTauEstimator.h"
#include "VelocityYawController.h"
#include <array>
#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <Eigen/Geometry>
#include <geometry_msgs/msg/point.hpp>
#include <geometry_msgs/msg/point_stamped.hpp>
#include <geometry_msgs/msg/quaternion.hpp>
#include <mutex>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <opencv2/core.hpp>
#include <quadrotor_msgs/msg/bfctrl_statue.hpp>
#include <quadrotor_msgs/msg/command.hpp>
#include <quadrotor_msgs/msg/takeoff_land.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/imu.hpp>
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

private:
    inline void InitCircleState();
    inline void GetInitPath();
    void SetupMPC();
    void SetupROS();
    void OdomCallback(const nav_msgs::msg::Odometry::SharedPtr msg);
    void IMUCallback(const sensor_msgs::msg::Imu::ConstSharedPtr msg);
    void DepthCallback(const sensor_msgs::msg::Image::ConstSharedPtr msg);
    void GlobalGoalCallback(
        const geometry_msgs::msg::PointStamped::ConstSharedPtr msg);
    void QuadStatueCallback(
        const quadrotor_msgs::msg::BfctrlStatue::ConstSharedPtr msg);

    bool BfctrlNotReciveTakeoffMsg(double curTime);
    bool BfctrlNotReciveLandMsg(double curTime);

    void GetCurStateQuad(double curTime);

    void Step();
    void PubCmd(std::vector<double> &u);
    void PubSlowDownCmd();
    double UpdateVelocityYaw(const Eigen::Vector3d &velocity);
    void UpdateOnlineTau(double curTime);
    void PublishTauFitStatus(double curTime);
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

    ObstacleAvoidanceMPC mHighLvlMpc;
    DepthCostInference mDepthCostInference;

    COGFilter mCogFilter;
    OnlineTauEstimator mTauEstimator;
    std::vector<double> mAppliedTaus;
    bool mParamTauFitEnable;
    double mLastTauStatusTime;
    double mLastTauLogTime;
    std::array<bool, OnlineTauEstimator::kAxisCount> mLastTauReady;

    rclcpp::Publisher<quadrotor_msgs::msg::Command>::SharedPtr mPubCmd;
    rclcpp::Publisher<quadrotor_msgs::msg::TakeoffLand>::SharedPtr
        mPubTakeoffLand;
    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr mPubTrajVis;
    rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr
        mPubTauFitStatus;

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
        rclcpp::Time stamp;
    };

    std::vector<double> mVecStateQuad;
    std::vector<double> mStateGlobalGoal;

    std::vector<std::vector<double>> mRefPath;
    std::vector<DepthFeatureFrame> mDepthFrames;
    std::mutex mDepthFeatureMutex;
    std::mutex mStateMutex;
    double mTimePos;
    Eigen::Quaterniond mQuat;
    Eigen::Vector3d mPos;
    Eigen::Vector3d mVel;
    Eigen::Vector3d mAcc;
};
#endif
