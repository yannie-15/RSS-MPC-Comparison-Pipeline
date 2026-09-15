#pragma once

#include "ocp_builder.hpp"

#include <memory>
#include <vector>

namespace rss_mpc::detail {

struct SolverResult {
    int status{-1};
    int iterations{0};
    double solve_time_ms{0.0};
    double residual_stationarity{0.0};
    double residual_equality{0.0};
    double residual_inequality{0.0};
    double residual_complementarity{0.0};
    std::vector<Vec3> controls;
    std::vector<std::vector<double>> states;
};

class HpipmOcpQcqpSolver {
public:
    explicit HpipmOcpQcqpSolver(const PlannerConfig& config);
    ~HpipmOcpQcqpSolver();
    HpipmOcpQcqpSolver(const HpipmOcpQcqpSolver&) = delete;
    HpipmOcpQcqpSolver& operator=(const HpipmOcpQcqpSolver&) = delete;

    SolverResult solve(const OcpProblem& problem);

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

double maximumConvexConstraintViolation(const OcpProblem& problem,
                                        const SolverResult& solution);

}  // namespace rss_mpc::detail

