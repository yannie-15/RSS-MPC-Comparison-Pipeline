#ifndef RSS_DETAIL_INSPECTION_HPP
#define RSS_DETAIL_INSPECTION_HPP

#include <algorithm>
#include <cstddef>
#include <variant>

#include "rss/diagnostics.hpp"

extern "C" {
#include <hpipm_d_ocp_qcqp.h>
#include <hpipm_d_ocp_qcqp_ipm.h>
}

namespace rss::detail {

// Read the raw status and quality diagnostics once, even for failed solves.
template<int K>
void recordSolverDiagnostics(
    d_ocp_qcqp_ipm_ws& workspace, const double (&anchor)[K][3],
    double proximal_weight, double reference_constant, double objective_offset,
    double elapsed, SolverIterationDiagnostics& diagnostics)
{
    diagnostics = SolverIterationDiagnostics{};
    diagnostics.reference_objective_constant = reference_constant;
    diagnostics.translation_objective_offset = objective_offset;
    for (int k = 0; k < K; ++k)
        for (int j = 0; j < 3; ++j)
            diagnostics.proximal_objective_constant += proximal_weight * anchor[k][j] * anchor[k][j];
    diagnostics.solve_time_seconds = elapsed;
    d_ocp_qcqp_ipm_get_status(&workspace, &diagnostics.status);
    d_ocp_qcqp_ipm_get_iter(&workspace, &diagnostics.iterations);
    d_ocp_qcqp_ipm_get_obj(&workspace, &diagnostics.hpipm_objective);
    d_ocp_qcqp_ipm_get_max_res_stat(
        &workspace, &diagnostics.max_residual_stationarity);
    d_ocp_qcqp_ipm_get_max_res_eq(
        &workspace, &diagnostics.max_residual_equality);
    d_ocp_qcqp_ipm_get_max_res_ineq(
        &workspace, &diagnostics.max_residual_inequality);
    d_ocp_qcqp_ipm_get_max_res_comp(
        &workspace, &diagnostics.max_residual_complementarity);
}

// These stateless bases keep the existing read-only C++ API for the bridge,
// tests and experiments. All buffers belong to the concrete backend or planner.
template<class Backend, int K>
class BackendInspection {
    friend Backend;
    BackendInspection() = default;
    BackendInspection(const BackendInspection&) = delete;
    const Backend& backend() const noexcept { return static_cast<const Backend&>(*this); }

public:
    int nativeStateDimension() const noexcept { return nativeDimensions().nx[0]; }
    const d_ocp_qcqp_dim& nativeDimensions() const noexcept { return backend().dimension_; }
    const d_ocp_qcqp& nativeProblem() const noexcept { return backend().problem_; }
    const d_ocp_qcqp_ipm_arg& nativeSolverArguments() const noexcept { return backend().argument_; }
    std::size_t nativeProblemMemoryBytes() const noexcept { return nativeProblem().memsize; }
    std::size_t nativeSolutionMemoryBytes() const noexcept { return backend().solution_.memsize; }
    std::size_t nativeArgumentMemoryBytes() const noexcept { return nativeSolverArguments().memsize; }
    std::size_t nativeWorkspaceMemoryBytes() const noexcept { return backend().workspace_.memsize; }
    double referenceObjectiveConstant() const noexcept { return backend().reference_objective_constant_; }

    const double (*executionRawVelocity() const noexcept)[3] { return backend().output_.velocity; }

    void copyZeroControlStateSequence(double (&x)[K + 1][6]) const
    {
        for (int k = 0; k <= K; ++k)
            std::copy_n(backend().zero_control_state_[k], 6, x[k]);
    }

    // Restored objective in [u;x] order, excluding the constant in 1/2 z'H z + g'z.
    int copyObjectiveStage(int stage, double (&H)[9][9], double (&g)[9]) const
    {
        const auto& dim = nativeDimensions();
        const auto& problem = nativeProblem();
        if (stage < 0 || stage > K) return 0;
        const int n = dim.nu[stage] + dim.nx[stage];
        for (int i = 0; i < 9; ++i) {
            g[i] = i < n ? problem.rqz[stage].pa[i] : 0.;
            for (int j = 0; j < 9; ++j)
                H[i][j] = i < n && j < n ?
                    BLASFEO_DMATEL(problem.RSQrq + stage, std::max(i,j), std::min(i,j)) : 0.;
        }
        return n;
    }
};

template<class Planner>
class PlannerInspection {
    friend Planner;
    PlannerInspection() = default;
    PlannerInspection(const PlannerInspection&) = delete;
    const Planner& planner() const noexcept { return static_cast<const Planner&>(*this); }

    template<class Query>
    decltype(auto) withBackend(Query query) const noexcept
    {
        return std::visit(query, planner().backend_);
    }

public:
    const SolverIterationDiagnostics* diagnostics() const noexcept { return planner().step_.rounds; }
    bool allIterationsSolved() const noexcept { return planner().step_.all_solved; }
    double prepareTimeSeconds() const noexcept { return planner().step_.prepare_seconds; }
    static constexpr int maximumOuterIterations() noexcept { return Planner::kMaximumOuterIterations; }

    int nativeStateDimension() const noexcept
    { return withBackend([](const auto& backend) { return backend.nativeStateDimension(); }); }
    std::size_t nativeProblemMemoryBytes() const noexcept
    { return withBackend([](const auto& backend) { return backend.nativeProblemMemoryBytes(); }); }
    std::size_t nativeSolutionMemoryBytes() const noexcept
    { return withBackend([](const auto& backend) { return backend.nativeSolutionMemoryBytes(); }); }
    std::size_t nativeArgumentMemoryBytes() const noexcept
    { return withBackend([](const auto& backend) { return backend.nativeArgumentMemoryBytes(); }); }
    std::size_t nativeWorkspaceMemoryBytes() const noexcept
    { return withBackend([](const auto& backend) { return backend.nativeWorkspaceMemoryBytes(); }); }
    // Facade owns exactly one backend in variant storage sized for the largest.
    std::size_t backendStorageBytes() const noexcept { return sizeof(planner().backend_); }
    const d_ocp_qcqp_dim& nativeDimensions() const noexcept
    { return withBackend([](const auto& backend) -> const d_ocp_qcqp_dim& { return backend.nativeDimensions(); }); }
    const double (*executionRawVelocity() const noexcept)[3]
    { return withBackend([](const auto& backend) { return backend.executionRawVelocity(); }); }
    bool executionRawVelocityAvailable() const noexcept
    { return planner().step_.last.usable; }
    double referenceObjectiveConstant() const noexcept
    { return withBackend([](const auto& backend) { return backend.referenceObjectiveConstant(); }); }

    const ExecutionSelectionDiagnostics& executionDiagnostics() const noexcept
    {
        return planner().step_.last;
    }
    const double (*executionAnchor() const noexcept)[3]
    { return planner().u_hat_; }
    const double (*executionRawState() const noexcept)[6]
    { return planner().x_; }
    const d_ocp_qcqp_ipm_arg& nativeSolverArguments() const noexcept
    {
        return withBackend([](const auto& backend) -> const d_ocp_qcqp_ipm_arg& { return backend.nativeSolverArguments(); });
    }
};

}  // namespace rss::detail

#endif  // RSS_DETAIL_INSPECTION_HPP
