#include "hpipm_solver.hpp"

#include <hpipm_d_ocp_qcqp.h>
#include <hpipm_d_ocp_qcqp_dim.h>
#include <hpipm_d_ocp_qcqp_ipm.h>
#include <hpipm_d_ocp_qcqp_sol.h>

#include <algorithm>
#include <chrono>
#include <cstdlib>
#include <cstring>
#include <limits>
#include <stdexcept>
#include <utility>

namespace rss_mpc::detail {
namespace {

struct FreeDeleter {
    void operator()(void* pointer) const noexcept { std::free(pointer); }
};

using Memory = std::unique_ptr<void, FreeDeleter>;

Memory allocate(hpipm_size_t size) {
    void* memory = std::calloc(1, static_cast<std::size_t>(size));
    if (memory == nullptr) {
        throw std::bad_alloc();
    }
    return Memory(memory);
}

Matrix concatenateQq(const StageModel& stage) {
    Matrix out(kStateDim, kStateDim * static_cast<int>(stage.constraints.size()));
    for (std::size_t q = 0; q < stage.constraints.size(); ++q) {
        for (int col = 0; col < kStateDim; ++col) {
            for (int row = 0; row < kStateDim; ++row) {
                out(row, static_cast<int>(q) * kStateDim + col) = stage.constraints[q].Qq(row, col);
            }
        }
    }
    return out;
}

Matrix concatenateSq(const StageModel& stage) {
    Matrix out(kControlDim, kStateDim * static_cast<int>(stage.constraints.size()));
    for (std::size_t q = 0; q < stage.constraints.size(); ++q) {
        for (int col = 0; col < kStateDim; ++col) {
            for (int row = 0; row < kControlDim; ++row) {
                out(row, static_cast<int>(q) * kStateDim + col) = stage.constraints[q].Sq(row, col);
            }
        }
    }
    return out;
}

Matrix concatenateRq(const StageModel& stage) {
    Matrix out(kControlDim, kControlDim * static_cast<int>(stage.constraints.size()));
    for (std::size_t q = 0; q < stage.constraints.size(); ++q) {
        for (int col = 0; col < kControlDim; ++col) {
            for (int row = 0; row < kControlDim; ++row) {
                out(row, static_cast<int>(q) * kControlDim + col) = stage.constraints[q].Rq(row, col);
            }
        }
    }
    return out;
}

Matrix concatenateVectors(const StageModel& stage, bool state_vector) {
    const int rows = state_vector ? kStateDim : kControlDim;
    Matrix out(rows, static_cast<int>(stage.constraints.size()));
    for (std::size_t q = 0; q < stage.constraints.size(); ++q) {
        const auto& source = state_vector ? stage.constraints[q].qq : stage.constraints[q].rq;
        for (int row = 0; row < rows; ++row) {
            out(row, static_cast<int>(q)) = source[static_cast<std::size_t>(row)];
        }
    }
    return out;
}

std::vector<double> upperBounds(const StageModel& stage) {
    std::vector<double> result;
    result.reserve(stage.constraints.size());
    for (const auto& constraint : stage.constraints) {
        result.push_back(constraint.upper);
    }
    return result;
}

}  // namespace

struct HpipmOcpQcqpSolver::Impl {
    explicit Impl(const PlannerConfig& cfg) : config(cfg) {
        const int horizon = config.horizon;
        dim_memory = allocate(d_ocp_qcqp_dim_memsize(horizon));
        d_ocp_qcqp_dim_create(horizon, &dim, dim_memory.get());
        for (int stage = 0; stage <= horizon; ++stage) {
            d_ocp_qcqp_dim_set_nx(stage, kStateDim, &dim);
            d_ocp_qcqp_dim_set_nu(stage, stage < horizon ? kControlDim : 0, &dim);
            d_ocp_qcqp_dim_set_nbx(stage, stage == 0 ? kStateDim : 0, &dim);
            d_ocp_qcqp_dim_set_nbu(stage, 0, &dim);
            d_ocp_qcqp_dim_set_ng(stage, 0, &dim);
            const int wheel_count = static_cast<int>(config.wheels.size());
            int nq = wheel_count;
            if (stage == 0) {
                nq = 2 * wheel_count;
            } else if (stage < horizon) {
                nq = 3 * wheel_count;
            }
            d_ocp_qcqp_dim_set_nq(stage, nq, &dim);
            d_ocp_qcqp_dim_set_ns(stage, 0, &dim);
            d_ocp_qcqp_dim_set_nbxe(stage, 0, &dim);
            d_ocp_qcqp_dim_set_nbue(stage, 0, &dim);
            d_ocp_qcqp_dim_set_nge(stage, 0, &dim);
            d_ocp_qcqp_dim_set_nqe(stage, 0, &dim);
        }

        qp_memory = allocate(d_ocp_qcqp_memsize(&dim));
        d_ocp_qcqp_create(&dim, &qp, qp_memory.get());
        solution_memory = allocate(d_ocp_qcqp_sol_memsize(&dim));
        d_ocp_qcqp_sol_create(&dim, &solution, solution_memory.get());

        argument_memory = allocate(d_ocp_qcqp_ipm_arg_memsize(&dim));
        d_ocp_qcqp_ipm_arg_create(&dim, &argument, argument_memory.get());
        d_ocp_qcqp_ipm_arg_set_default(SPEED, &argument);
        int max_iterations = config.hpipm_max_iterations;
        double tolerance = config.hpipm_tolerance;
        double mu0 = 10.0;
        // Match the verified Python golden path: initialize and clip every
        // primal/dual variable before solving a QCQP with active nq blocks.
        int warm_start = 2;
        d_ocp_qcqp_ipm_arg_set_iter_max(&max_iterations, &argument);
        d_ocp_qcqp_ipm_arg_set_tol_stat(&tolerance, &argument);
        d_ocp_qcqp_ipm_arg_set_tol_eq(&tolerance, &argument);
        d_ocp_qcqp_ipm_arg_set_tol_ineq(&tolerance, &argument);
        d_ocp_qcqp_ipm_arg_set_tol_comp(&tolerance, &argument);
        d_ocp_qcqp_ipm_arg_set_mu0(&mu0, &argument);
        d_ocp_qcqp_ipm_arg_set_warm_start(&warm_start, &argument);

        workspace_memory = allocate(d_ocp_qcqp_ipm_ws_memsize(&dim, &argument));
        d_ocp_qcqp_ipm_ws_create(&dim, &argument, &workspace, workspace_memory.get());
    }

    PlannerConfig config;
    d_ocp_qcqp_dim dim{};
    d_ocp_qcqp qp{};
    d_ocp_qcqp_sol solution{};
    d_ocp_qcqp_ipm_arg argument{};
    d_ocp_qcqp_ipm_ws workspace{};
    Memory dim_memory;
    Memory qp_memory;
    Memory solution_memory;
    Memory argument_memory;
    Memory workspace_memory;
};

HpipmOcpQcqpSolver::HpipmOcpQcqpSolver(const PlannerConfig& config)
    : impl_(std::make_unique<Impl>(config)) {}

HpipmOcpQcqpSolver::~HpipmOcpQcqpSolver() = default;

SolverResult HpipmOcpQcqpSolver::solve(const OcpProblem& problem) {
    if (problem.horizon != impl_->config.horizon ||
        static_cast<int>(problem.stages.size()) != problem.horizon + 1) {
        throw std::invalid_argument("OCP problem dimensions differ from solver dimensions");
    }

    d_ocp_qcqp_set_all_zero(&impl_->qp);
    for (int stage = 0; stage < problem.horizon; ++stage) {
        d_ocp_qcqp_set_A(stage, const_cast<double*>(problem.A.data()), &impl_->qp);
        d_ocp_qcqp_set_B(stage, const_cast<double*>(problem.B.data()), &impl_->qp);
        d_ocp_qcqp_set_b(stage,
                         const_cast<double*>(problem.dynamics_bias[static_cast<std::size_t>(stage)].data()),
                         &impl_->qp);
    }

    for (int stage = 0; stage <= problem.horizon; ++stage) {
        const auto& data = problem.stages[static_cast<std::size_t>(stage)];
        d_ocp_qcqp_set_Q(stage, const_cast<double*>(data.Q.data()), &impl_->qp);
        d_ocp_qcqp_set_q(stage, const_cast<double*>(data.q.data()), &impl_->qp);
        if (stage < problem.horizon) {
            d_ocp_qcqp_set_S(stage, const_cast<double*>(data.S.data()), &impl_->qp);
            d_ocp_qcqp_set_R(stage, const_cast<double*>(data.R.data()), &impl_->qp);
            d_ocp_qcqp_set_r(stage, const_cast<double*>(data.r.data()), &impl_->qp);
        }

        auto q_q = concatenateQq(data);
        auto q_vector = concatenateVectors(data, true);
        auto upper = upperBounds(data);
        d_ocp_qcqp_set_Qq(stage, q_q.data(), &impl_->qp);
        d_ocp_qcqp_set_qq(stage, q_vector.data(), &impl_->qp);
        d_ocp_qcqp_set_uq(stage, upper.data(), &impl_->qp);
        if (stage < problem.horizon) {
            auto s_q = concatenateSq(data);
            auto r_q = concatenateRq(data);
            auto r_vector = concatenateVectors(data, false);
            d_ocp_qcqp_set_Sq(stage, s_q.data(), &impl_->qp);
            d_ocp_qcqp_set_Rq(stage, r_q.data(), &impl_->qp);
            d_ocp_qcqp_set_rq(stage, r_vector.data(), &impl_->qp);
        }
    }

    std::array<int, kStateDim> state_indices{{0, 1, 2, 3, 4, 5}};
    d_ocp_qcqp_set_idxbx(0, state_indices.data(), &impl_->qp);
    d_ocp_qcqp_set_lbx(0, const_cast<double*>(problem.initial_state.data()), &impl_->qp);
    d_ocp_qcqp_set_ubx(0, const_cast<double*>(problem.initial_state.data()), &impl_->qp);

    const auto start = std::chrono::steady_clock::now();
    d_ocp_qcqp_ipm_solve(&impl_->qp, &impl_->solution, &impl_->argument, &impl_->workspace);
    const auto stop = std::chrono::steady_clock::now();

    SolverResult result;
    result.solve_time_ms = std::chrono::duration<double, std::milli>(stop - start).count();
    d_ocp_qcqp_ipm_get_status(&impl_->workspace, &result.status);
    d_ocp_qcqp_ipm_get_iter(&impl_->workspace, &result.iterations);
    d_ocp_qcqp_ipm_get_max_res_stat(&impl_->workspace, &result.residual_stationarity);
    d_ocp_qcqp_ipm_get_max_res_eq(&impl_->workspace, &result.residual_equality);
    d_ocp_qcqp_ipm_get_max_res_ineq(&impl_->workspace, &result.residual_inequality);
    d_ocp_qcqp_ipm_get_max_res_comp(&impl_->workspace, &result.residual_complementarity);

    result.states.resize(static_cast<std::size_t>(problem.horizon + 1),
                         std::vector<double>(kStateDim, 0.0));
    result.controls.resize(static_cast<std::size_t>(problem.horizon));
    for (int stage = 0; stage <= problem.horizon; ++stage) {
        d_ocp_qcqp_sol_get_x(stage, &impl_->solution,
                             result.states[static_cast<std::size_t>(stage)].data());
        if (stage < problem.horizon) {
            std::array<double, kControlDim> u{};
            d_ocp_qcqp_sol_get_u(stage, &impl_->solution, u.data());
            result.controls[static_cast<std::size_t>(stage)] = {u[0], u[1], u[2]};
        }
    }
    return result;
}

double maximumConvexConstraintViolation(const OcpProblem& problem,
                                        const SolverResult& solution) {
    if (solution.states.size() != problem.stages.size() ||
        solution.controls.size() != static_cast<std::size_t>(problem.horizon)) {
        return std::numeric_limits<double>::infinity();
    }
    double maximum = 0.0;
    for (int stage = 0; stage <= problem.horizon; ++stage) {
        const auto& x = solution.states[static_cast<std::size_t>(stage)];
        std::vector<double> u(kControlDim, 0.0);
        if (stage < problem.horizon) {
            const auto& source = solution.controls[static_cast<std::size_t>(stage)];
            u = {source.x, source.y, source.z};
        }
        for (const auto& constraint : problem.stages[static_cast<std::size_t>(stage)].constraints) {
            double value = 0.5 * quadratic(constraint.Qq, x) + dot(constraint.qq, x) - constraint.upper;
            if (stage < problem.horizon) {
                value += 0.5 * quadratic(constraint.Rq, u) + dot(constraint.rq, u);
                const auto sq_x = matVec(constraint.Sq, x);
                value += dot(u, sq_x);
            }
            maximum = std::max(maximum, value);
        }
    }
    return maximum;
}

}  // namespace rss_mpc::detail
