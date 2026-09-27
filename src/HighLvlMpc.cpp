#include "HighLvlMpc.h"

#include <algorithm>
#include <stdexcept>

namespace {
constexpr std::size_t kCollisionCostCoeffDim = 28;
constexpr std::size_t kExpectedWeightsDim = 22;
}

ObstacleAvoidanceMPC::ObstacleAvoidanceMPC() {
}
ObstacleAvoidanceMPC::ObstacleAvoidanceMPC(double T, double dt,
                                           std::string soPath) {
    mT = T;
    mDt = dt;
    mN = T / dt;
    mDimX = 9;
    mDimU = 3;

    double aMinZ = 1.;
    double aMaxZ = 20.;
    double aMaxXy = 10.;
    casadi::Dict ipopt_options;
    ipopt_options["verbose"] = false;
    ipopt_options["ipopt.tol"] = 1.e-4;
    ipopt_options["ipopt.max_iter"] = 10;
    ipopt_options["ipopt.warm_start_init_point"] = "yes";
    ipopt_options["ipopt.print_level"] = 0;
    ipopt_options["print_time"] = false;

    std::vector<double> quadS0(mDimX, 0.0);
    std::vector<double> quadU0(mDimU, 0.0);
    std::vector<double> uMin = {-aMaxXy, -aMaxXy, aMinZ};
    std::vector<double> uMax = {aMaxXy, aMaxXy, aMaxZ};
    std::vector<double> xMin = std::vector<double>(mDimX, -casadi::inf);
    std::vector<double> xMax = std::vector<double>(mDimX, casadi::inf);
    std::vector<double> gMin = std::vector<double>(mDimX, 0);
    std::vector<double> gMax = std::vector<double>(mDimX, 0);
    mNlpW0 = quadS0;
    mLbw = xMin;
    mUbw = xMax;
    mLbg = gMin;
    mUbg = gMax;
    for (int i = 0; i < mN; i++) {
        mNlpW0.insert(mNlpW0.end(), quadU0.begin(), quadU0.end());
        mNlpW0.insert(mNlpW0.end(), quadS0.begin(), quadS0.end());
        mLbw.insert(mLbw.end(), uMin.begin(), uMin.end());
        mLbw.insert(mLbw.end(), xMin.begin(), xMin.end());
        mUbw.insert(mUbw.end(), uMax.begin(), uMax.end());
        mUbw.insert(mUbw.end(), xMax.begin(), xMax.end());
        mLbg.insert(mLbg.end(), gMin.begin(), gMin.end());
        mUbg.insert(mUbg.end(), gMax.begin(), gMax.end());
    }
    mSolver = casadi::nlpsol("solve", "ipopt", soPath, ipopt_options);
    ipopt_options["ipopt.max_iter"] = 10;
    mSolverFaster = casadi::nlpsol("solve", "ipopt", soPath, ipopt_options);
    mWeights = {100, 100, 100, 1,  1,  1,  0., 0., 0., 0.0, 10,
                10,  0,   1,   1,  0., 0., 0., 1.,  1., 1., 1.};
    mTau = {0.01, 0.01, 0.01};
    mGains = {1, 1, 1};
}
void ObstacleAvoidanceMPC::SetupWeights(const std::vector<double> &weights) {
    if (weights.size() != kExpectedWeightsDim) {
        throw std::invalid_argument(
            "collision-cost MPC requires 22 objective weights");
    }
    mWeights = weights;
}
void ObstacleAvoidanceMPC::SetupTau(const std::vector<double> &tau) {
    if (tau.size() != static_cast<std::size_t>(mDimU)) {
        throw std::invalid_argument("MPC tau vector must contain 3 values");
    }
    mTau = tau;
}
void ObstacleAvoidanceMPC::SetupGains(const std::vector<double> &gains) {
    if (gains.size() != static_cast<std::size_t>(mDimU)) {
        throw std::invalid_argument("MPC gain vector must contain 3 values");
    }
    mGains = gains;
}
void ObstacleAvoidanceMPC::SetDroneAccelLimits(const double aMinZ,
                                               const double aMaxZ,
                                               const double aMaxXy) {
    std::vector<double> uMin = {-aMaxXy, -aMaxXy, aMinZ};
    std::vector<double> uMax = {aMaxXy, aMaxXy, aMaxZ};
    std::vector<double> xMin = std::vector<double>(mDimX, -casadi::inf);
    std::vector<double> xMax = std::vector<double>(mDimX, casadi::inf);
    std::vector<double> gMin = std::vector<double>(mDimX, 0);
    std::vector<double> gMax = std::vector<double>(mDimX, 0);
    mLbw = xMin;
    mUbw = xMax;
    mLbg = gMin;
    mUbg = gMax;
    for (int i = 0; i < mN; i++) {
        mLbw.insert(mLbw.end(), uMin.begin(), uMin.end());
        mLbw.insert(mLbw.end(), xMin.begin(), xMin.end());
        mUbw.insert(mUbw.end(), uMax.begin(), uMax.end());
        mUbw.insert(mUbw.end(), xMax.begin(), xMax.end());
        mLbg.insert(mLbg.end(), gMin.begin(), gMin.end());
        mUbg.insert(mUbg.end(), gMax.begin(), gMax.end());
    }
}
void ObstacleAvoidanceMPC::SetInitialWaypoints(
    const std::vector<std::vector<double>> &waypoints) {
    const size_t waypointCount =
        std::min(waypoints.size(), static_cast<size_t>(mN + 1));
    for (size_t k = 0; k < waypointCount; ++k) {
        if (waypoints[k].size() < 3) {
            continue;
        }
        const size_t stateOffset = k * static_cast<size_t>(mDimX + mDimU);
        if (stateOffset + 2 >= mNlpW0.size()) {
            break;
        }
        const size_t stateValueCount =
            std::min(waypoints[k].size(), static_cast<size_t>(mDimX));
        for (size_t axis = 0; axis < stateValueCount; ++axis) {
            mNlpW0[stateOffset + axis] = waypoints[k][axis];
        }
        if (waypoints[k].size() >= static_cast<size_t>(mDimX) &&
            stateOffset + static_cast<size_t>(mDimX + mDimU) <=
                mNlpW0.size()) {
            const size_t controlOffset =
                stateOffset + static_cast<size_t>(mDimX);
            mNlpW0[controlOffset + 0] = waypoints[k][6];
            mNlpW0[controlOffset + 1] = waypoints[k][7];
            mNlpW0[controlOffset + 2] = waypoints[k][8] + 9.81;
        }
    }
}
double ObstacleAvoidanceMPC::Solve(
    const std::vector<double> &vecRefStates, std::vector<double> &u,
    std::vector<std::vector<double>> &x0Array, bool faster) {
    const std::size_t expectedReferenceParameters =
        static_cast<std::size_t>(mDimX) +
        static_cast<std::size_t>(mN * mDimX) +
        static_cast<std::size_t>(mN) * kCollisionCostCoeffDim +
        static_cast<std::size_t>(mDimX);
    if (vecRefStates.size() != expectedReferenceParameters) {
        throw std::invalid_argument(
            "collision-cost MPC reference parameter vector has wrong size");
    }
    std::vector<double> refStatesCopy = vecRefStates;
    for (double gain : mGains) {
        refStatesCopy.push_back(gain);
    }
    for (double tau : mTau) {
        refStatesCopy.push_back(tau);
    }
    for (double weight : mWeights) {
        refStatesCopy.push_back(weight);
    }
    casadi::DM refStates = refStatesCopy;
    casadi::DMDict args;
    args["x0"] = mNlpW0;
    args["lbx"] = mLbw;
    args["ubx"] = mUbw;
    args["p"] = refStates;
    args["lbg"] = mLbg;
    args["ubg"] = mUbg;
    casadi::DMDict sol;
    if (faster) {
        sol = mSolverFaster(args);
    } else {
        sol = mSolver(args);
    }
    std::vector<double> sol_x0 = sol["x"].get_elements();
    u.clear();
    u.resize(mDimU);
    for (int i = 0; i < mDimU; i++) {
        u[i] = sol_x0[i + mDimX];
    }
    mNlpW0 = sol_x0;
    x0Array.clear();
    const std::size_t packedStageSize =
        static_cast<std::size_t>(mDimX + mDimU);
    const std::size_t terminalStateSize = static_cast<std::size_t>(mDimX);
    for (std::size_t i = 0; i < sol_x0.size() - terminalStateSize; ++i) {
        if (i % packedStageSize == 0) {
            x0Array.push_back(std::vector<double>());
        }
        x0Array.back().push_back(sol_x0[i]);
    }
    return static_cast<double>(sol["f"]);
}
