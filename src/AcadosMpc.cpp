#include "AcadosMpc.h"

#include "AvoidMpcAcados.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <dlfcn.h>
#include <limits>
#include <stdexcept>
#include <utility>

namespace {
constexpr int kStateDim = AVOID_MPC_ACADOS_STATE_DIM;
constexpr int kControlDim = AVOID_MPC_ACADOS_CONTROL_DIM;
constexpr int kCoeffDim = AVOID_MPC_ACADOS_COST_COEFF_DIM;
constexpr int kWeightsDim = AVOID_MPC_ACADOS_WEIGHTS_DIM;
constexpr double kGravity = 9.81;

template <typename Function>
Function LoadSymbol(void *library, const char *name) {
    dlerror();
    void *symbol = dlsym(library, name);
    const char *error = dlerror();
    if (error != nullptr || symbol == nullptr) {
        throw std::runtime_error(std::string("missing acados ABI symbol ") +
                                 name + ": " +
                                 (error == nullptr ? "unknown error" : error));
    }
    static_assert(sizeof(Function) == sizeof(symbol),
                  "function and data pointers must have equal size");
    Function function;
    std::memcpy(&function, &symbol, sizeof(function));
    return function;
}
}  // namespace

struct AcadosMpc::Impl {
    using Create = AvoidMpcAcadosHandle *(*)(int, double);
    using Destroy = void (*)(AvoidMpcAcadosHandle *);
    using Horizon = int (*)(const AvoidMpcAcadosHandle *);
    using ProblemDataSize = int (*)(const AvoidMpcAcadosHandle *);
    using SetControlBounds = int (*)(AvoidMpcAcadosHandle *, const double *,
                                     const double *);
    using SetWarmStart = int (*)(AvoidMpcAcadosHandle *, const double *, int,
                                 const double *, int);
    using Solve = int (*)(AvoidMpcAcadosHandle *, const double *, int,
                          double *, double *, int, double *, int, double *,
                          double *);
    using StatusString = const char *(*)(int);
    using SetDynamics = int (*)(AvoidMpcAcadosHandle *, const double *, const double *);

    ~Impl() {
        if (handle != nullptr && destroy != nullptr) {
            destroy(handle);
        }
        if (library != nullptr) {
            dlclose(library);
        }
    }

    void *library = nullptr;
    AvoidMpcAcadosHandle *handle = nullptr;
    Create create = nullptr;
    Destroy destroy = nullptr;
    Horizon getHorizon = nullptr;
    ProblemDataSize getProblemDataSize = nullptr;
    SetControlBounds setControlBounds = nullptr;
    SetWarmStart setWarmStart = nullptr;
    Solve solve = nullptr;
    StatusString statusString = nullptr;
    SetDynamics setDynamics = nullptr;

    int horizon = 0;
    int problemDataSize = 0;
    std::vector<double> weights;
    std::vector<double> tau;
    std::vector<double> gains;
    std::vector<double> stateGuess;
    std::vector<double> controlGuess;
    std::vector<double> nextPredictedState;
    double predictedPositionDelta = std::numeric_limits<double>::quiet_NaN();
};

AcadosMpc::AcadosMpc(int horizonSteps, double dt,
                     const std::string &libraryPath)
    : mImpl(std::make_unique<Impl>()) {
    if (horizonSteps <= 0 || !std::isfinite(dt) || dt <= 0.0 ||
        !std::isfinite(horizonSteps * dt)) {
        throw std::invalid_argument("acados MPC N and dt must be finite and positive");
    }
    mImpl->library = dlopen(libraryPath.c_str(), RTLD_NOW | RTLD_LOCAL);
    if (mImpl->library == nullptr) {
        const char *error = dlerror();
        throw std::runtime_error("failed to load acados MPC library " +
                                 libraryPath + ": " +
                                 (error == nullptr ? "unknown error" : error));
    }

    mImpl->create = LoadSymbol<Impl::Create>(
        mImpl->library, "avoid_mpc_acados_create_configured");
    mImpl->destroy = LoadSymbol<Impl::Destroy>(
        mImpl->library, "avoid_mpc_acados_destroy");
    mImpl->getHorizon = LoadSymbol<Impl::Horizon>(
        mImpl->library, "avoid_mpc_acados_horizon");
    mImpl->getProblemDataSize = LoadSymbol<Impl::ProblemDataSize>(
        mImpl->library, "avoid_mpc_acados_problem_data_size");
    mImpl->setControlBounds = LoadSymbol<Impl::SetControlBounds>(
        mImpl->library, "avoid_mpc_acados_set_control_bounds");
    mImpl->setWarmStart = LoadSymbol<Impl::SetWarmStart>(
        mImpl->library, "avoid_mpc_acados_set_warm_start");
    mImpl->solve = LoadSymbol<Impl::Solve>(
        mImpl->library, "avoid_mpc_acados_solve");
    mImpl->statusString = LoadSymbol<Impl::StatusString>(
        mImpl->library, "avoid_mpc_acados_status_string");
    // Legacy bundles remain usable until online identification is enabled.
    dlerror();
    void *dynamicsSymbol = dlsym(mImpl->library, "avoid_mpc_acados_set_dynamics");
    if (dlerror() == nullptr && dynamicsSymbol != nullptr) {
        std::memcpy(&mImpl->setDynamics, &dynamicsSymbol, sizeof(dynamicsSymbol));
    }

    mImpl->handle = mImpl->create(horizonSteps, dt);
    if (mImpl->handle == nullptr) {
        throw std::runtime_error("failed to create acados MPC solver");
    }
    mImpl->horizon = mImpl->getHorizon(mImpl->handle);
    mImpl->problemDataSize = mImpl->getProblemDataSize(mImpl->handle);
    const int configuredHorizon = horizonSteps;
    if (mImpl->horizon != configuredHorizon) {
        throw std::invalid_argument(
            "acados MPC horizon mismatch: library N=" +
            std::to_string(mImpl->horizon) + ", configuration N=" +
            std::to_string(configuredHorizon));
    }
    const int expectedProblemDataSize =
        kStateDim + mImpl->horizon * kStateDim +
        mImpl->horizon * kCoeffDim + kStateDim + 2 * kControlDim +
        kWeightsDim;
    if (mImpl->problemDataSize != expectedProblemDataSize) {
        throw std::runtime_error("acados MPC ABI reports an unexpected input size");
    }

    mImpl->weights.assign(kWeightsDim, 0.0);
    mImpl->tau.assign(kControlDim, 1.0);
    mImpl->gains.assign(kControlDim, 1.0);
    mImpl->stateGuess.assign(
        static_cast<std::size_t>(mImpl->horizon + 1) * kStateDim, 0.0);
    mImpl->controlGuess.assign(
        static_cast<std::size_t>(mImpl->horizon) * kControlDim, 0.0);
}

AcadosMpc::~AcadosMpc() = default;
AcadosMpc::AcadosMpc(AcadosMpc &&) noexcept = default;
AcadosMpc &AcadosMpc::operator=(AcadosMpc &&) noexcept = default;

void AcadosMpc::SetupWeights(const std::vector<double> &weights) {
    if (weights.size() != kWeightsDim) {
        throw std::invalid_argument("acados MPC requires 22 objective weights");
    }
    mImpl->weights = weights;
}

void AcadosMpc::SetupTau(const std::vector<double> &tau) {
    if (tau.size() != kControlDim) {
        throw std::invalid_argument("acados MPC tau vector must contain 3 values");
    }
    if (!std::all_of(tau.begin(), tau.end(),
                     [](double value) { return std::isfinite(value); })) {
        throw std::invalid_argument("acados MPC tau values must be finite");
    }
    mImpl->tau = tau;
}

void AcadosMpc::SetupGains(const std::vector<double> &gains) {
    if (gains.size() != kControlDim) {
        throw std::invalid_argument("acados MPC gain vector must contain 3 values");
    }
    mImpl->gains = gains;
}

void AcadosMpc::SetupDynamics(const std::vector<double> &drag,
                             const std::vector<double> &rotation) {
    if (drag.size() != 3 || rotation.size() != 9) {
        throw std::invalid_argument("dynamics requires drag[3] and rotation[9]");
    }
    if (mImpl->setDynamics == nullptr) {
        throw std::runtime_error(
            "online identification requires regenerating the acados solver with tools/mpc_obstacle_acados.py");
    }
    if (mImpl->setDynamics(mImpl->handle, drag.data(), rotation.data()) != 0) {
        throw std::invalid_argument("invalid drag or horizon rotation");
    }
}

void AcadosMpc::SetDroneAccelLimits(double aMinZ, double aMaxZ,
                                    double aMaxXy) {
    const double lower[kControlDim] = {-aMaxXy, -aMaxXy, aMinZ};
    const double upper[kControlDim] = {aMaxXy, aMaxXy, aMaxZ};
    const int status =
        mImpl->setControlBounds(mImpl->handle, lower, upper);
    if (status != 0) {
        throw std::invalid_argument(
            std::string("failed to set acados MPC control bounds: ") +
            mImpl->statusString(status));
    }
}

void AcadosMpc::SetInitialWaypoints(
    const std::vector<std::vector<double>> &waypoints) {
    const std::size_t waypointCount = std::min(
        waypoints.size(), static_cast<std::size_t>(mImpl->horizon + 1));
    for (std::size_t stage = 0; stage < waypointCount; ++stage) {
        if (waypoints[stage].size() < 3) {
            continue;
        }
        const std::size_t stateValueCount =
            std::min(waypoints[stage].size(),
                     static_cast<std::size_t>(kStateDim));
        std::copy_n(waypoints[stage].begin(), stateValueCount,
                    mImpl->stateGuess.begin() + stage * kStateDim);
        if (stage < static_cast<std::size_t>(mImpl->horizon) &&
            waypoints[stage].size() >= kStateDim) {
            mImpl->controlGuess[stage * kControlDim + 0] =
                waypoints[stage][6];
            mImpl->controlGuess[stage * kControlDim + 1] =
                waypoints[stage][7];
            mImpl->controlGuess[stage * kControlDim + 2] =
                waypoints[stage][8] + kGravity;
        }
    }

    const int status = mImpl->setWarmStart(
        mImpl->handle, mImpl->stateGuess.data(),
        static_cast<int>(mImpl->stateGuess.size()),
        mImpl->controlGuess.data(),
        static_cast<int>(mImpl->controlGuess.size()));
    if (status != 0) {
        throw std::runtime_error(
            std::string("failed to set acados MPC warm start: ") +
            mImpl->statusString(status));
    }
}

double AcadosMpc::Solve(const std::vector<double> &vecRefStates,
                        std::vector<double> &u,
                        std::vector<std::vector<double>> &x0Array,
                        bool faster) {
    (void)faster;
    mImpl->predictedPositionDelta = std::numeric_limits<double>::quiet_NaN();
    mImpl->nextPredictedState.clear();
    const int expectedReferenceSize =
        kStateDim + mImpl->horizon * kStateDim +
        mImpl->horizon * kCoeffDim + kStateDim;
    if (vecRefStates.size() !=
        static_cast<std::size_t>(expectedReferenceSize)) {
        throw std::invalid_argument(
            "acados MPC reference parameter vector has wrong size");
    }

    std::vector<double> problemData;
    problemData.reserve(static_cast<std::size_t>(mImpl->problemDataSize));
    problemData.insert(problemData.end(), vecRefStates.begin(),
                       vecRefStates.end());
    problemData.insert(problemData.end(), mImpl->gains.begin(),
                       mImpl->gains.end());
    problemData.insert(problemData.end(), mImpl->tau.begin(),
                       mImpl->tau.end());
    problemData.insert(problemData.end(), mImpl->weights.begin(),
                       mImpl->weights.end());

    std::vector<double> firstControl(kControlDim, 0.0);
    double objective = std::numeric_limits<double>::quiet_NaN();
    double elapsedMs = 0.0;
    const int status = mImpl->solve(
        mImpl->handle, problemData.data(), static_cast<int>(problemData.size()),
        firstControl.data(), mImpl->stateGuess.data(),
        static_cast<int>(mImpl->stateGuess.size()),
        mImpl->controlGuess.data(),
        static_cast<int>(mImpl->controlGuess.size()), &objective, &elapsedMs);
    (void)elapsedMs;
    if (status != 0 || !std::isfinite(objective)) {
        std::fprintf(stderr,
                     "[AcadosMpc] Solve failed: status=%d (%s), "
                     "objective=%.17g, elapsed_ms=%.3f, "
                     "initial_x=%.6f, initial_vx=%.6f, initial_ax=%.6f\n",
                     status, mImpl->statusString(status), objective, elapsedMs,
                     vecRefStates[0], vecRefStates[3], vecRefStates[6]);
        u.clear();
        x0Array.clear();
        return std::numeric_limits<double>::quiet_NaN();
    }

    const std::size_t lastOffset =
        static_cast<std::size_t>(kStateDim);
    mImpl->predictedPositionDelta = std::hypot(
        mImpl->stateGuess[lastOffset] - mImpl->stateGuess[0],
        mImpl->stateGuess[lastOffset + 1] - mImpl->stateGuess[1],
        mImpl->stateGuess[lastOffset + 2] - mImpl->stateGuess[2]);

    u = std::move(firstControl);
    mImpl->nextPredictedState.assign(mImpl->stateGuess.begin() + kStateDim,
                                    mImpl->stateGuess.begin() + 2 * kStateDim);
    x0Array.assign(static_cast<std::size_t>(mImpl->horizon),
                   std::vector<double>(kStateDim + kControlDim, 0.0));
    for (int stage = 0; stage < mImpl->horizon; ++stage) {
        std::copy_n(mImpl->stateGuess.begin() + stage * kStateDim, kStateDim,
                    x0Array[stage].begin());
        std::copy_n(mImpl->controlGuess.begin() + stage * kControlDim,
                    kControlDim, x0Array[stage].begin() + kStateDim);
    }
    return objective;
}

double AcadosMpc::GetPredictedPositionDelta() const {
    return mImpl->predictedPositionDelta;
}

const std::vector<double> &AcadosMpc::GetNextPredictedState() const {
    return mImpl->nextPredictedState;
}
