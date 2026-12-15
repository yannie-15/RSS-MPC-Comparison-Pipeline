#include "rss/detail/solution.hpp"

#include <cmath>
#include <limits>

// Exercise the raw-result contract without relying on an IPM exit path.
int main()
{
    constexpr int K = 2;
    const double Q[3][3]{{1.,0.,0.}, {0.,1.,0.}, {0.,0.,1.}};
    rss::detail::Solution<K, 6> output(Q, Q);
    rss::detail::StepDiagnostics<3> step;
    const double initial[3]{1.,0.,0.};
    const double anchor[K][3]{};
    double u[K][3]{{2.,0.,0.}};
    double x[K + 1][6]{};

    step.rounds[0].status = SUCCESS;
    output.record(anchor, u, x, .01, step.rounds[0]);
    // This deliberately inconsistent final iterate must not be replaced
    // by the successful first iterate or a synthesized zero increment.
    u[0][0] = 7.;
    x[1][0] = 4.;
    step.rounds[1].status = MAX_ITER;
    output.record(anchor, u, x, .01, step.rounds[1]);
    step.finish(2, 2, initial, u[0]);
    if (!step.rounds[1].accepted || !step.last.usable || step.last.kind != 2 ||
        step.last.outer != 2 || step.last.status != MAX_ITER || step.all_solved ||
        step.next_velocity[0] != 8. || step.rounds[1].task_cost != 65.) return 1;

    step.rounds[2].status = SUCCESS;
    output.record(anchor, u, x, .01, step.rounds[2]);
    step.finish(3, 3, initial, u[0]);
    if (step.last.kind != 1 || step.last.status != SUCCESS || step.all_solved) return 2;

    u[0][0] = std::numeric_limits<double>::quiet_NaN();
    step.rounds[2] = {};
    step.rounds[2].status = NAN_SOL;
    output.record(anchor, u, x, .01, step.rounds[2]);
    step.finish(3, 3, initial, u[0]);
    if (step.last.usable || step.rounds[2].accepted || step.last.kind != 0 ||
        step.last.status != NAN_SOL || !std::isnan(step.next_velocity[0])) return 3;
    return 0;
}
