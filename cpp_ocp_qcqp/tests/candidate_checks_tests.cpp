#include "rss/detail/candidate_checks.hpp"

#include <cmath>
#include <iostream>
#include <limits>

namespace {
constexpr int K = 6;
constexpr int N = 4;
int failures = 0;

void expect(bool condition, const char* message)
{
    if (!condition) {
        std::cerr << message << '\n';
        ++failures;
    }
}

struct Fixture {
    double wheels[N][2]{{.3275, .1675}, {-.3275, .1675},
                        {-.3275, -.1675}, {.3275, -.1675}};
    double Q[3][3]{{30., 0., 0.}, {0., 30., 0.}, {0., 0., 1.}};
    double R[3][3]{{.3, 0., 0.}, {0., .3, 0.}, {0., 0., .3}};
    double pose[3]{.05, .1, .2};
    double reference[K + 1][3]{};
    double initial[3]{1., 0., 0.};
    double u[K][3]{};
    double anchor[K][3]{};
    double raw[K + 1][6]{};
    double rebuilt[K + 1][6]{};
    rss::detail::CandidateChecks<K, N> checks{
        .01, wheels, Q, R, 5., 5. * 3.14159265358979323846};

    void prepare()
    {
        checks.prepareMpcStep(pose, reference, initial);
        checks.rebuild(u, raw);
    }

    rss::detail::CandidateCheckResult evaluate()
    {
        return checks.evaluate(u, raw, anchor, rebuilt);
    }
};

void feasible_stationary_sequence()
{
    Fixture f;
    f.prepare();
    const auto result = f.evaluate();
    expect(result.finite && result.model_feasible && result.convex_feasible &&
           result.actuator_feasible && result.passed && result.anchor_feasible,
           "A physically and convex-feasible zero increment must pass both eligibility checks");
    expect(result.dynamics_residual == 0., "Matching raw/rebuilt states must have zero residual");
    expect(result.true_cost == f.checks.cost(f.u, f.raw), "Cost must use the reconstructed prediction");
    expect(f.rebuilt[1][3] == 1., "Body velocity must start from actual initial velocity");
}

void original_feasible_but_convex_infeasible()
{
    Fixture f;
    f.u[0][0] = -.5;
    f.prepare();
    const auto result = f.evaluate();
    expect(result.finite && result.model_feasible && result.actuator_feasible && result.passed,
           "Straight-line slowdown should satisfy the original model and actuator check");
    expect(!result.convex_feasible && !result.anchor_feasible && result.convex_steering_violation > 1e-8,
           "A physically executable candidate outside the convex subset cannot update the RSS anchor");
    for (int k = 0; k < K; ++k)
        for (int j = 0; j < 3; ++j)
            f.anchor[k][j] = f.u[k][j];
    const auto at_anchor = f.evaluate();
    expect(at_anchor.passed && at_anchor.convex_feasible && at_anchor.anchor_feasible,
           "The same original-feasible sequence must also qualify for an anchor at its own linearization");
}

void wheel_speed_constraints()
{
    Fixture f;
    f.u[0][0] = 5.;
    f.prepare();
    const auto result = f.evaluate();
    expect(!result.model_feasible && !result.convex_feasible && !result.passed && !result.anchor_feasible,
           "Wheel speed beyond its limit must be rejected");
    expect(result.wheel_violation > .99 && result.convex_wheel_violation > 10.,
           "Linear-speed and squared-speed constraint units must be kept separate");

    Fixture small_excess;
    small_excess.initial[0] = 4.99;
    small_excess.u[0][0] = .01000001;
    small_excess.prepare();
    const auto near = small_excess.evaluate();
    expect(near.finite && near.model_feasible && near.actuator_feasible && near.passed &&
           near.wheel_violation < 1e-6,
           "The original norm check retains its existing threshold");
    expect(near.convex_wheel_violation > 1e-8 && !near.convex_feasible && !near.anchor_feasible,
           "The QCQP squared-speed constraint keeps its 1e-8 anchor threshold without vetoing physical execution");
}

void raw_state_and_initial_condition()
{
    Fixture f;
    f.prepare();
    f.raw[4][2] += 1e-5;
    const auto inconsistent_prediction = f.evaluate();
    expect(!inconsistent_prediction.passed && !inconsistent_prediction.anchor_feasible,
           "A prediction inconsistent with dynamics must be rejected");
    f.prepare();
    f.raw[0][3] += 1e-5;
    const auto wrong_initial_velocity = f.evaluate();
    expect(!wrong_initial_velocity.passed && !wrong_initial_velocity.anchor_feasible,
           "A candidate with a wrong initial velocity must be rejected");
}

void authorized_wheel_tolerance_keeps_actuator_gate()
{
    Fixture later;
    later.initial[0] = 4.9;
    later.u[1][0] = .100005;
    later.prepare();
    const auto within = later.evaluate();
    expect(within.wheel_violation > 1e-6 && within.wheel_violation < 1e-5 &&
           within.model_feasible && within.actuator_feasible && within.passed,
           "Authorized 1e-5 m/s norm tolerance applies to the predicted original wheel model");
    later.u[1][0] = .10002;
    later.prepare();
    expect(!later.evaluate().model_feasible,
           "Original wheel excess above 1e-5 m/s must still fail");

    Fixture first;
    first.initial[0] = 4.9;
    first.u[0][0] = .100006;
    first.prepare();
    const auto transition = first.evaluate();
    expect(transition.model_feasible && !transition.actuator_feasible && !transition.passed,
           "The next actuator wheel gate remains vmax*(1+1e-6), independent of the norm tolerance");
}

void actual_turning_at_small_speed()
{
    Fixture f;
    f.initial[0] = 1e-4;
    f.u[0][0] = -1e-4;
    f.u[0][1] = 1e-4;
    f.prepare();
    const auto result = f.evaluate();
    expect(result.model_feasible, "An absolute cone threshold can hide a turn at very low wheel speed");
    expect(!result.actuator_feasible && !result.passed && !result.anchor_feasible &&
           result.max_first_steering_rate > 100.,
           "The direct steering-rate check must reject that turn");
}

void zero_speed_control()
{
    Fixture f;
    f.initial[0] = 0.;
    f.prepare();
    expect(f.evaluate().passed, "At zero speed a completely zero sequence requests no wheel turning");
    f.u[0][0] = 1e-4;
    f.prepare();
    expect(!f.evaluate().actuator_feasible,
           "Starting a zero-speed wheel without measured steering orientation is not certified");
    f.u[0][0] = 0.;
    f.u[5][0] = 1e-4;
    f.prepare();
    expect(!f.evaluate().actuator_feasible,
           "The zero-speed exception is restricted to the complete zero sequence");
}

void nonfinite_values()
{
    Fixture f;
    f.prepare();
    f.u[0][0] = std::numeric_limits<double>::quiet_NaN();
    expect(!f.evaluate().finite && !f.evaluate().passed, "NaN controls must be rejected");
    f.u[0][0] = 0.;
    f.prepare();
    f.raw[2][1] = std::numeric_limits<double>::infinity();
    expect(!f.evaluate().finite, "Infinite raw prediction states must be rejected");
}

void nonfinite_convex_diagnostics()
{
    Fixture f;
    f.prepare();
    f.anchor[1][0] = std::numeric_limits<double>::quiet_NaN();
    const auto invalid_anchor = f.evaluate();
    expect(invalid_anchor.finite && invalid_anchor.model_feasible &&
           invalid_anchor.actuator_feasible && invalid_anchor.passed,
           "A nonfinite proxy anchor must not veto an otherwise finite physical execution candidate");
    expect(!invalid_anchor.convex_finite && !invalid_anchor.convex_feasible && !invalid_anchor.anchor_feasible &&
           !std::isfinite(invalid_anchor.convex_steering_violation),
           "A nonfinite proxy anchor must remain visible and cannot qualify a new RSS anchor");

    Fixture overflow;
    overflow.anchor[0][0] = 1e200;
    overflow.prepare();
    const auto overflowed_proxy = overflow.evaluate();
    expect(overflowed_proxy.finite && overflowed_proxy.model_feasible &&
           overflowed_proxy.actuator_feasible && overflowed_proxy.passed,
           "Overflow confined to the convex proxy must not invalidate finite physical checks");
    expect(!overflowed_proxy.convex_finite && !overflowed_proxy.convex_feasible && !overflowed_proxy.anchor_feasible &&
           !std::isfinite(overflowed_proxy.convex_steering_violation),
           "An overflowed convex diagnostic must remain visible and prevent an RSS anchor update");
}
} // namespace

int main()
{
    feasible_stationary_sequence();
    original_feasible_but_convex_infeasible();
    wheel_speed_constraints();
    raw_state_and_initial_condition();
    authorized_wheel_tolerance_keeps_actuator_gate();
    actual_turning_at_small_speed();
    zero_speed_control();
    nonfinite_values();
    nonfinite_convex_diagnostics();
    if (failures) return 1;
    std::cout << "Candidate constraint checks passed\n";
    return 0;
}
