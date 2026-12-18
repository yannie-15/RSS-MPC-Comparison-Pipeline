// Compare V3 tracking with direct calls to the native three-state backend.
#include "rss/velocity_planner.hpp"
#include <algorithm>
#include <cmath>
#include <iostream>
#include <limits>
#include <stdexcept>

namespace {
constexpr int K = RSS_CPP_PREDICTION_HORIZON, N = 4;
struct TestVelocityPlanner : rss::VelocityPlanner<K, N> {
    using VelocityPlanner::VelocityPlanner;
    using VelocityPlanner::backend_;
    using VelocityPlanner::u_;
};
void require(bool value, const char* message) {
    if (!value) throw std::runtime_error(message);
}
float squaredNorm(const float (&v)[3]) {
    return v[0]*v[0] + v[1]*v[1] + v[2]*v[2];
}
void same(float a, float b, const char* message) {
    require(std::isfinite(a) && a == b, message);
}
float quadratic(const float (&v)[3], const float (&W)[3][3]) {
    float result=0.F;
    for (int i=0;i<3;++i) for(int j=0;j<3;++j) result+=v[i]*W[i][j]*v[j];
    return result;
}

// Choose the reference so the unconstrained minimum is u[0] = (d,0,0),
// u[k>0] = 0. With Q_v = I, R = r I and a zero anchor, stationarity at
// the first step requires reference[1].vx = vx[1] + (r + rho)*d.
// The small straight-line increment keeps all wheel inequalities inactive.
void checkAnalyticVelocity(rss::RobotConfig<N> config) {
    constexpr float r = 0.3F, d = 0.05F;
    for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 3; ++j) {
            config.Q_v[i][j] = i == j ? 1.0F : 0.0F;
            config.R[i][j] = i == j ? r : 0.0F;
        }
    }
    rss::detail::VelocityBackend<K, N> backend(config);
    const float velocity[3]{0.7F, 0.0F, 0.0F};
    float reference[K + 1][3]{};
    for (int k = 1; k <= K; ++k) reference[k][0] = velocity[0] + d;
    reference[1][0] += (r + config.proximal_weight) * d;
    float increments[K][3]{};
    backend.prepareMpcStep(reference);
    backend.solveConvexSubproblem(velocity, increments);
    float max_error = 0.0F;
    for (int k = 0; k < K; ++k) {
        for (int j = 0; j < 3; ++j) {
            const float u = increments[k][j];
            require(std::isfinite(u), "nonfinite analytic V3 control");
            const float expected = k == 0 && j == 0 ? d : 0.0F;
            max_error = std::max(max_error, std::abs(u - expected));
        }
    }
    std::cout << "V3 analytic max error " << max_error << '\n';
    // A displacement of sqrt(epsilon) changes the unit quadratic by epsilon.
    require(max_error <= std::sqrt(std::numeric_limits<float>::epsilon()),
            "analytic V3 optimum");
}
}

int main() {
    try {
        const float wheels[N][2]{{.3275F,.1675F},{-.3275F,.1675F},{-.3275F,-.1675F},{.3275F,-.1675F}};
        const float Qv[3][3]{{2.F,.3F,.1F},{.3F,1.5F,.2F},{.1F,.2F,.7F}};
        const float R[3][3]{{.3F,.02F,0.F},{.02F,.4F,.03F},{0.F,.03F,.5F}};
        constexpr float rho=.01F;
        rss::RobotConfig<N> config{};
        for(int i=0;i<3;++i)for(int j=0;j<3;++j)
            require(config.Q_v[i][j]==(i==j ? 1.F : 0.F),"default velocity weight must be identity");
        config.control_period_s = .01F;
        for (int wheel = 0; wheel < N; ++wheel)
            std::copy_n(wheels[wheel], 2, config.wheel_positions_m[wheel]);
        for (int i = 0; i < 3; ++i) {
            std::copy_n(Qv[i], 3, config.Q_v[i]);
            std::copy_n(R[i], 3, config.R[i]);
        }
        config.max_wheel_speed_mps = 5.F;
        config.max_wheel_steering_rate_rad_per_s = 15.707963267948966F;
        config.proximal_weight = rho;
        rss::detail::VelocityBackend<K, N> backend(config);
        TestVelocityPlanner planner(config);
        float velocity[3]{.7F,.03F,.1F};
        float reference[K+1][3]{}, raw_u[K][3]{};
        // Row zero deliberately differs: it must never enter the objective.
        reference[0][0]=99.F; reference[0][1]=-80.F; reference[0][2]=30.F;
        for(int k=1;k<=K;++k) {
            reference[k][0]=.7F+.02F*k;
            reference[k][1]=.03F+.001F*k;
            reference[k][2]=.1F+.003F*k;
        }
        backend.prepareMpcStep(reference);
        backend.solveConvexSubproblem(velocity,raw_u);
        reference[0][0] = 0.F;
        planner.backend_.prepareMpcStep(reference);
        planner.backend_.solveConvexSubproblem(velocity,planner.u_);
        require(planner.backend_.workspace_.status == backend.workspace_.status, "first round status");
        float objective = 0.F, hold_objective = 0.F;
        float predicted[3]{velocity[0],velocity[1],velocity[2]};
        for (int k = 0; k < K; ++k) {
            float error[3]{}, held_error[3]{};
            for (int j = 0; j < 3; ++j) {
                same(planner.u_[k][j],raw_u[k][j],"first round control");
                predicted[j] += raw_u[k][j];
                error[j] = predicted[j] - reference[k+1][j];
                held_error[j] = velocity[j] - reference[k+1][j];
            }
            objective += quadratic(error,Qv) + quadratic(raw_u[k],R) + rho*squaredNorm(raw_u[k]);
            hold_objective += quadratic(held_error,Qv);
        }
        require(objective < hold_objective,"V3 tracking objective for the moving reference");

        // The two-round solve starts at zero and then uses the full first control sequence.
        backend.solveConvexSubproblem(velocity,raw_u);
        planner.calculate(reference,velocity);
        require(planner.backend_.workspace_.status == backend.workspace_.status, "last round status");
        const auto& anchor = planner.backend_.anchor_;
        for (int j = 0; j < 3; ++j)
            same(anchor[0][j], velocity[j], "initial V3 velocity");
        std::copy_n(velocity, 3, predicted);
        for (int k = 0; k < K; ++k) {
            float dv[3], raw_dv[3];
            s_ocp_qcqp_sol_get_x(k + 1, &planner.backend_.solution_, dv);
            s_ocp_qcqp_sol_get_x(k + 1, &backend.solution_, raw_dv);
            for (int j = 0; j < 3; ++j) {
                same(planner.u_[k][j],raw_u[k][j],"second round control");
                const float next = anchor[k+1][j] + dv[j];
                same(next, backend.anchor_[k+1][j] + raw_dv[j], "V3 native velocity");
                require(std::abs(next - (predicted[j] + raw_u[k][j])) <= 8*K*std::numeric_limits<float>::epsilon(),
                        "V3 velocity dynamics");
                predicted[j] = next;
            }
        }
        checkAnalyticVelocity(config);
        return 0;
    } catch(const std::exception& error) {
        std::cerr << "FAIL: " << error.what() << '\n';
        return 1;
    }
}
