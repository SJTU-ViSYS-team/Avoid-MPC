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
        Eigen::Matrix4d Tbc;
    };
    struct ConParam {
        struct Identification {
            bool enabled;
            std::string topic;
            Eigen::Vector3d initialDrag;
            double applyTimeConstant, maxTauRate, maxDragRate;
        } identification;
        double dt;
        int N;
        double conDt;
        int maxIter;
        double speed;
        std::vector<double> weights;
        double blockedDeltaPThreshold;
        std::vector<double> gains;
        std::vector<double> taus;
        std::string soPath;

        double aMinZ;
        double aMaxZ;
        double aMaxXy;

        Eigen::Vector3d rotorDragCoefficients;
        Eigen::Vector3d rotorDragQuadraticCoefficients;

        double decay;

        bool useOdomEst;
        bool onlyTrustVel;

        double slowDownKp;
        double slowDownKd;

        double yawTimeConstant;
        double yawMinHorizontalSpeed;

        std::string depthCostEncoderPath;
        std::string depthCostCurrentEncoderPath;
        std::string depthCostMlpPath;
        double depthCostFovXHalfTan;
        double depthCostFovYHalfTan;
        double depthCostFovMaxDepth;
        double depthCostKeyframeOverlapThreshold;
        double depthCostSpeedMtp;
        int depthCostFeatureDim;
        double droneRadius;
        double inflationCoefficient;
        double collisionRq;
        int depthCostIntraOpThreads;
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
