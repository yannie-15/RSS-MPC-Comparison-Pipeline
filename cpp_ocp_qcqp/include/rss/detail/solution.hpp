#ifndef RSS_DETAIL_SOLUTION_HPP
#define RSS_DETAIL_SOLUTION_HPP

#include <algorithm>
#include <cmath>
#include <limits>

#include "rss/diagnostics.hpp"

namespace rss::detail {

// One round of solver output. There is no history of candidate trajectories.
template<int K, int NX>
struct Solution {
    static_assert(K > 0 && (NX == 3 || NX == 6));
    double Q[3][3]{};
    double R[3][3]{};
    double velocity[K + 1][3]{};
    double velocity_reference[NX == 3 ? K + 1 : 1][3]{};

    Solution(const double (&state_cost)[3][3], const double (&control_cost)[3][3])
    {
        for (int i = 0; i < 3; ++i) {
            std::copy_n(state_cost[i], 3, Q[i]);
            std::copy_n(control_cost[i], 3, R[i]);
        }
    }

    // V3 solves only for body velocities. Pose is derived for the common API.
    void composeVelocityState(const double* pose, double dt, double (&x)[K + 1][6]) const
    {
        const double c = std::cos(pose[2]), s = std::sin(pose[2]);
        std::copy_n(pose, 3, x[0]);
        for (int k = 0; k <= K; ++k) {
            const auto& v = velocity[k];
            std::copy_n(v, 3, x[k] + 3);
            if (k == K) break;
            x[k+1][0] = x[k][0] + dt * (c*v[0] - s*v[1]);
            x[k+1][1] = x[k][1] + dt * (s*v[0] + c*v[1]);
            x[k+1][2] = x[k][2] + dt * v[2];
        }
    }

    void record(const double (&anchor)[K][3], const double (&u)[K][3],
                const double (&x)[K + 1][6], double rho, SolverIterationDiagnostics& round)
    {
        if constexpr (NX == 6)
            for (int k = 0; k <= K; ++k) std::copy_n(x[k] + 3, 3, velocity[k]);

        round.accepted = finite(u);
        round.solution_finite = round.accepted && finite(x);
        if (!round.solution_finite) return;

        round.task_cost = round.proximal_cost = 0.;
        for (int k = 0; k < K; ++k) {
            double error[3];
            for (int j = 0; j < 3; ++j) {
                if constexpr (NX == 3)
                    error[j] = velocity[k + 1][j] - velocity_reference[k + 1][j];
                else
                    error[j] = x[k + 1][j];
                const double delta = u[k][j] - anchor[k][j];
                round.proximal_cost += rho * delta * delta;
            }
            for (int i = 0; i < 3; ++i)
                for (int j = 0; j < 3; ++j) {
                    round.task_cost += error[i] * Q[i][j] * error[j];
                    round.task_cost += u[k][i] * R[i][j] * u[k][j];
                }
        }
    }

private:
    template<class Matrix>
    static bool finite(const Matrix& values)
    {
        for (const auto& row : values)
            for (double value : row)
                if (!std::isfinite(value)) return false;
        return true;
    }
};

}  // namespace rss::detail

#endif  // RSS_DETAIL_SOLUTION_HPP
