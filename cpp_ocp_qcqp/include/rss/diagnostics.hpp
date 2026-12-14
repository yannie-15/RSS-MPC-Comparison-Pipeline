#ifndef RSS_DIAGNOSTICS_HPP
#define RSS_DIAGNOSTICS_HPP

#include <limits>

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
    bool accepted{}; // Accepted for the next RSS anchor; execution is recorded separately.
    double task_cost{std::numeric_limits<double>::quiet_NaN()}; // Full horizon task only.
    double proximal_cost{std::numeric_limits<double>::quiet_NaN()}; // rho * sum ||u-anchor||^2.
    double reference_objective_constant{};
    double proximal_objective_constant{};
    double translation_objective_offset{};
};

}  // namespace rss

#endif  // RSS_DIAGNOSTICS_HPP
