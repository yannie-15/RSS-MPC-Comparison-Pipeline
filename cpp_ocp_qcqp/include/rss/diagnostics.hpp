#ifndef RSS_DIAGNOSTICS_HPP
#define RSS_DIAGNOSTICS_HPP

#include <algorithm>
#include <chrono>
#include <limits>
#include <variant>

extern "C" {
#include <hpipm_common.h>
}

namespace rss {

// Diagnostics for one HPIPM solve of a convexified subproblem.  The
// objective reported by HPIPM excludes objective constants (notably
// rho * ||anchor||^2 and velocity reference constants). The native value
// also uses the existing zero-hold affine coordinates; the reported offset
// reconstructs the original lifted objective when the native value is finite.
struct SolverIterationDiagnostics {
    int status{-1};
    int iterations{};
    double max_residual_stationarity{};
    double max_residual_equality{};
    double max_residual_inequality{};
    double max_residual_complementarity{};
    double hpipm_objective{};
    double solve_time_seconds{};
    bool solution_finite{}; // Returned control/state values, not KKT quality diagnostics.
    bool accepted{}; // A finite U can be copied into the next RSS anchor.
    double task_cost{std::numeric_limits<double>::quiet_NaN()}; // Full horizon task only.
    double proximal_cost{std::numeric_limits<double>::quiet_NaN()}; // rho * sum ||u-anchor||^2.
    double reference_objective_constant{};
    double proximal_objective_constant{};
    double translation_objective_offset{};
};

namespace detail {

struct ExecutionSelectionDiagnostics {
    bool usable{}; // Numerical output available. No execution feasibility test.
    bool approximate{};
    int kind{}; // 0 unavailable, 1 SUCCESS, 2 other HPIPM status.
    int status{-1};
    int outer{};
    int attempt{-1};
    double solver_objective{std::numeric_limits<double>::quiet_NaN()};
    double solver_residuals[4]{};
};

template<class Function>
double measureSeconds(Function function)
{
    const auto start = std::chrono::steady_clock::now();
    function();
    return std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
}

// Keep the three C ABI slots, including rounds skipped after early termination.
template<int MaxRounds>
struct StepDiagnostics {
    SolverIterationDiagnostics rounds[MaxRounds]{};
    ExecutionSelectionDiagnostics last{};
    double next_velocity[3]{};
    double prepare_seconds{};
    bool all_solved{};

    template<class Backends, int K>
    void invalidate(Backends& backends, double (&anchor)[K][3], double (&u)[K][3], double (&x)[K + 1][6]) noexcept
    {
        *this = {};
        std::visit([](auto& backend) { backend.invalidateStep(); }, backends);
        const double missing = std::numeric_limits<double>::quiet_NaN();
        std::fill_n(next_velocity, 3, missing);
        for (auto& row : anchor) std::fill_n(row, 3, missing);
        for (auto& row : u) std::fill_n(row, 3, missing);
        for (auto& row : x) std::fill_n(row, 6, missing);
    }

    void finish(int attempted, int requested, const double (&velocity)[3], const double (&u0)[3])
    {
        for (int i = attempted; i < MaxRounds; ++i)
            rounds[i] = SolverIterationDiagnostics{};
        all_solved = attempted == requested;
        for (int i = 0; i < attempted; ++i)
            all_solved = all_solved && rounds[i].status == SUCCESS;

        const auto& round = rounds[attempted - 1];
        last.usable = attempted == requested && round.solution_finite;
        last.approximate = last.usable && round.status != SUCCESS;
        last.kind = !last.usable ? 0 : (last.approximate ? 2 : 1);
        last.status = round.status;
        last.outer = attempted;
        last.attempt = attempted - 1;
        last.solver_objective = round.hpipm_objective;
        last.solver_residuals[0] = round.max_residual_stationarity;
        last.solver_residuals[1] = round.max_residual_equality;
        last.solver_residuals[2] = round.max_residual_inequality;
        last.solver_residuals[3] = round.max_residual_complementarity;
        for (int j = 0; j < 3; ++j)
            next_velocity[j] = last.usable ? velocity[j] + u0[j] : std::numeric_limits<double>::quiet_NaN();
    }
};

}  // namespace detail

}  // namespace rss

#endif  // RSS_DIAGNOSTICS_HPP
