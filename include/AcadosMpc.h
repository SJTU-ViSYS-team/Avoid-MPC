#ifndef ACADOS_MPC_H
#define ACADOS_MPC_H

#include <memory>
#include <string>
#include <vector>

class AcadosMpc {
public:
    AcadosMpc(int horizonSteps, double dt, const std::string &libraryPath);
    ~AcadosMpc();

    AcadosMpc(const AcadosMpc &) = delete;
    AcadosMpc &operator=(const AcadosMpc &) = delete;
    AcadosMpc(AcadosMpc &&) noexcept;
    AcadosMpc &operator=(AcadosMpc &&) noexcept;

    void SetupWeights(const std::vector<double> &weights);
    void SetupTau(const std::vector<double> &tau);
    void SetupGains(const std::vector<double> &gains);
    // Requires a regenerated solver. Rotation is row-major horizon-to-world.
    void SetupDynamics(const std::vector<double> &drag,
                       const std::vector<double> &rotation);
    void SetDroneAccelLimits(double aMinZ, double aMaxZ, double aMaxXy);
    void SetInitialWaypoints(
        const std::vector<std::vector<double>> &waypoints);

    double Solve(const std::vector<double> &vecRefStates,
                 std::vector<double> &u,
                 std::vector<std::vector<double>> &x0Array,
                 bool faster = false);

    // ||p_N - p_0|| from the last solve, including the true terminal state.
    // NaN before the first successful solve or after a failed solve.
    double GetPredictedPositionDelta() const;

    // x_1 = [p, v, a] in the solver frame; a excludes gravity. Also available
    // for N=1, whose packed trajectory contains only x_0. Empty after failure.
    const std::vector<double> &GetNextPredictedState() const;

private:
    struct Impl;
    std::unique_ptr<Impl> mImpl;
};

#endif
