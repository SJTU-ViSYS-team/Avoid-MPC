#ifndef PARAMETERMANAGER_H
#define PARAMETERMANAGER_H
#include <Eigen/Core>
#include <rclcpp/rclcpp.hpp>
class ParameterManager {
public:
    static ParameterManager &GetInstance() {
        static ParameterManager instance;
        return instance;
    }
    struct PerceptionParam {
        bool visualize;
        double fx;
        double fy;
        double cx;
        double cy;
        double pixel2Meter;
        double depthMax;
        double depthMin;
        double resizeScale;
        double resizeCols;
        double resizeRows;
        Eigen::Matrix4d Tbc;
        double keyframeDistanceTh;
        int keyframeCountTh;
        int maxFrameCount;
    };
    struct ConParam {
        double dt;
        double T;
        double conDt;
        int maxIter;
        double speed;
        int nearestPointSum;
        std::vector<double> weights;
        std::vector<double> gains;
        std::vector<double> taus;
        std::string soPath;
        double droneRadius;

        double safetyDistance;

        double aMinZ;
        double aMaxZ;
        double aMaxXy;
        double aMaxYawDot;

        double decay;

        bool useOdomEst;
        bool onlyTrustVel;

        double slowDownKp;
        double slowDownKd;
    };
    struct TaskParam {
        std::string task;
        double speed;
        double height;
        double farestPoint;
    };
    void init(const rclcpp::Node::SharedPtr &nodeHandle);

    static const PerceptionParam &GetperceptionParam() {
        if (!GetInstance().isInit) {
            RCLCPP_ERROR(rclcpp::get_logger("avoid_mpc"),
                         "ParameterManager is not initialized.");
        }
        return GetInstance().perception;
    }
    static const ConParam &GetConParam() {
        if (!GetInstance().isInit) {
            RCLCPP_ERROR(rclcpp::get_logger("avoid_mpc"),
                         "ParameterManager is not initialized.");
        }
        return GetInstance().con;
    }
    static const TaskParam &GetTaskParam() {
        if (!GetInstance().isInit) {
            RCLCPP_ERROR(rclcpp::get_logger("avoid_mpc"),
                         "ParameterManager is not initialized.");
        }
        return GetInstance().task;
    }

private:
    bool isInit;
    PerceptionParam perception;
    ConParam con;
    TaskParam task;

private:
    ParameterManager();
    ParameterManager(const ParameterManager &) = delete;
    ParameterManager &operator=(const ParameterManager &) = delete;

    void SetupPerceptionParam(const rclcpp::Node::SharedPtr &nodeHandle);
    void SetupConParam(const rclcpp::Node::SharedPtr &nodeHandle);
    void SetupTaskParam(const rclcpp::Node::SharedPtr &nodeHandle);
};
using Param = ParameterManager;
#endif
