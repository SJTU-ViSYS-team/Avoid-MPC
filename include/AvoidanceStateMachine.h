#ifndef AVOIDANCE_STATE_MACHINE_H
#define AVOIDANCE_STATE_MACHINE_H
#include "COGFilter.h"
#include "FrameKDMap.h"
#include "HighLvlMpc.h"
#include <Eigen/Geometry>
#include <geometry_msgs/msg/point.hpp>
#include <geometry_msgs/msg/point_stamped.hpp>
#include <geometry_msgs/msg/quaternion.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <quadrotor_msgs/msg/bfctrl_statue.hpp>
#include <quadrotor_msgs/msg/command.hpp>
#include <quadrotor_msgs/msg/takeoff_land.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <visualization_msgs/msg/marker.hpp>
class AvoidanceStateMachine {
private:
    enum ProcessState {
        INIT = 0u,
        WAIT = 1u,
        TAKEOFF = 2u,
        TASK = 3u,
        LAND = 4u
    };
    using ObstacleList = std::vector<std::list<Eigen::Vector3d>>;

public:
    AvoidanceStateMachine(const rclcpp::Node::SharedPtr &nodeHandle);

private:
    inline void InitCircleState();
    inline void GetInitPath();
    void SetupMPC();
    void SetupROS();
    double GetYawFromPuat(double qw, double qx, double qy, double qz);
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
    bool ProcessWaypoints(ObstacleList &obstacles);
    bool PlanWapionts();
    std::vector<double> GetRefStates(const ObstacleList &obstacles);

    void PtCloudVisualization();
    void ObstacleVisualization(const ObstacleList &obstacles);
    void PathVisualization(const std::vector<std::vector<double>> &x0Array);
    geometry_msgs::msg::Quaternion GetQuatFromAcc(double accx, double accy,
                                                  double accz, double yaw);

private:
    rclcpp::Node::SharedPtr mNodeHandle;
    double mMpcDt;
    double mConDt;
    double mMpcT;
    int mMpcN;
    double mParamDecay;
    int mParamPointCount;
    std::string mStrTask;
    bool mbIsReceiveOdom;
    double mTakeoffLandTime;
    double mTakeoffLandZ;

    int mParamMPCMaxIter;

    int mParamNearestPointSum;

    bool mParamIsUseOdomEstimate;
    bool mParamOnlyTrustVel;
    double mParamSlowDownKp;
    double mParamSlowDownKd;

    double mParamSafteyDistance;

    double mSpeed;
    double mHeight;
    uint8_t mStatueQuad;
    ProcessState mStateProcess;

    ObstacleAvoidanceMPC mHighLvlMpc;

    FrameKDMap mKeyFrameMap;

    COGFilter mCogFilter;

    rclcpp::Publisher<quadrotor_msgs::msg::Command>::SharedPtr mPubCmd;
    rclcpp::Publisher<quadrotor_msgs::msg::TakeoffLand>::SharedPtr
        mPubTakeoffLand;
    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr mPubTrajVis;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr mPubPtCloud;
    rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr mPubObstacle;

    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr mSubOdom;
    rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr mSubDepth;
    rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr mSubIMU;
    rclcpp::Subscription<geometry_msgs::msg::PointStamped>::SharedPtr
        mSubGlobalGoal;
    rclcpp::Subscription<quadrotor_msgs::msg::BfctrlStatue>::SharedPtr
        mSubQuadStatue;
    rclcpp::TimerBase::SharedPtr mTimer;

    std::vector<double> mVecStateQuad;
    std::vector<double> mStateGlobalGoal;

    std::vector<std::vector<double>> mRefPath;
    ObstacleList mVecObstacles;
    double mTimePos;
    Eigen::Quaterniond mQuat;
    Eigen::Vector3d mPos;
    Eigen::Vector3d mVel;
    Eigen::Vector3d mAcc;
};
#endif
