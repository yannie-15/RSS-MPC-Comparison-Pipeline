#pragma once

#include "matrix.hpp"
#include "rss_mpc/planner.hpp"

#include <array>
#include <vector>

namespace rss_mpc::detail {

constexpr int kStateDim = 6;
constexpr int kControlDim = 3;

struct QuadraticConstraint {
    Matrix Qq{kStateDim, kStateDim};
    Matrix Sq{kControlDim, kStateDim};
    Matrix Rq{kControlDim, kControlDim};
    std::vector<double> qq = std::vector<double>(kStateDim, 0.0);
    std::vector<double> rq = std::vector<double>(kControlDim, 0.0);
    double upper{0.0};
};

struct StageModel {
    Matrix Q{kStateDim, kStateDim};
    Matrix S{kControlDim, kStateDim};
    Matrix R{kControlDim, kControlDim};
    std::vector<double> q = std::vector<double>(kStateDim, 0.0);
    std::vector<double> r = std::vector<double>(kControlDim, 0.0);
    std::vector<QuadraticConstraint> constraints;
};

struct OcpProblem {
    int horizon{0};
    Matrix A{kStateDim, kStateDim};
    Matrix B{kStateDim, kControlDim};
    std::vector<std::vector<double>> dynamics_bias;
    std::vector<StageModel> stages;
    std::vector<double> initial_state;
    double objective_constant{0.0};
};

OcpProblem buildOcpProblem(const PlannerConfig& config,
                           const PlannerInput& input,
                           const std::vector<Vec3>& anchor);

std::vector<Vec3> predictVelocitiesAsVec3(const Twist2D& initial,
                                          const std::vector<Vec3>& u);

std::pair<double, double> originalConstraintViolation(
    const PlannerConfig& config,
    const Twist2D& initial_velocity,
    const std::vector<Vec3>& u);

std::vector<Vec2> firstWheelVelocities(const PlannerConfig& config,
                                       const Twist2D& velocity);

}  // namespace rss_mpc::detail

