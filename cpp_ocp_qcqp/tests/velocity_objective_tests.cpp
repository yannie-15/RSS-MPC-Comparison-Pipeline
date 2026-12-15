// Compare V3 tracking with direct calls to the native three-state backend.
#include "rss/planner.hpp"
#include <algorithm>
#include <cmath>
#include <iostream>
#include <stdexcept>

namespace {
constexpr int K = RSS_CPP_PREDICTION_HORIZON, N = 4;
void require(bool value, const char* message) {
    if (!value) throw std::runtime_error(message);
}
double squaredNorm(const double (&v)[3]) {
    return v[0]*v[0] + v[1]*v[1] + v[2]*v[2];
}
void near(double a, double b, const char* message) {
    require(std::isfinite(a) && std::isfinite(b) &&
            std::abs(a-b) <= 2e-11*(1.+std::max(std::abs(a),std::abs(b))), message);
}
double quadratic(const double (&v)[3], const double (&W)[3][3]) {
    double result=0.;
    for (int i=0;i<3;++i) for(int j=0;j<3;++j) result+=v[i]*W[i][j]*v[j];
    return result;
}
}

int main() {
    try {
        const double wheels[N][2]{{.3275,.1675},{-.3275,.1675},{-.3275,-.1675},{.3275,-.1675}};
        const double Qv[3][3]{{2.,.3,.1},{.3,1.5,.2},{.1,.2,.7}};
        const double R[3][3]{{.3,.02,0.},{.02,.4,.03},{0.,.03,.5}};
        constexpr double rho=.01;
        rss::detail::HpipmBackend<K,N,3> backend(.01,wheels,Qv,R,5.,15.707963267948966,
            rho,SPEED_ABS);
        rss::RobotConfig<N> config{};
        require(config.tracking_mode==rss::TrackingMode::Position,"default task must be position");
        for(int i=0;i<3;++i)for(int j=0;j<3;++j)
            require(config.Q_v[i][j]==(i==j ? 1. : 0.),"default velocity weight must be identity");
        config.control_period_s = .01;
        for (int wheel = 0; wheel < N; ++wheel)
            std::copy_n(wheels[wheel], 2, config.wheel_positions_m[wheel]);
        for (int i = 0; i < 3; ++i) {
            std::copy_n(Qv[i], 3, config.Q_v[i]);
            std::copy_n(R[i], 3, config.R[i]);
        }
        config.max_wheel_speed_mps = 5.;
        config.max_wheel_steering_rate_rad_per_s = 15.707963267948966;
        config.tracking_mode = rss::TrackingMode::Velocity;
        config.proximal_weight = rho;
        rss::Planner<K,N> planner(config);
        double pose[3]{100.,-200.,.4}, velocity[3]{.7,.03,.1};
        double reference[K+1][3]{}, anchor[K][3]{}, raw_u[K][3]{};
        // Row zero deliberately differs: it must never enter the objective.
        reference[0][0]=99.; reference[0][1]=-80.; reference[0][2]=30.;
        for(int k=1;k<=K;++k) {
            reference[k][0]=.7+.02*k;
            reference[k][1]=.03+.001*k;
            reference[k][2]=.1+.003*k;
        }
        backend.prepareMpcStep(pose,reference,velocity);
        const int first_status = backend.solveConvexSubproblem(anchor,raw_u);
        reference[0][0] = 0.;
        require(planner.calculate(pose,reference,velocity,1) == first_status,
                "first round status");
        double objective = 0., hold_objective = 0.;
        for (int k = 0; k < K; ++k) {
            double error[3]{}, held_error[3]{};
            for (int j = 0; j < 3; ++j) {
                near(planner.controlSequence()[k][j],raw_u[k][j],"first round control");
                error[j] = backend.state(k+1)[j] - reference[k+1][j];
                held_error[j] = velocity[j] - reference[k+1][j];
            }
            objective += quadratic(error,Qv) + quadratic(raw_u[k],R) + rho*squaredNorm(raw_u[k]);
            hold_objective += quadratic(held_error,Qv);
            std::copy_n(raw_u[k],3,anchor[k]);
        }
        require(objective < hold_objective,"V3 tracking objective for the moving reference");

        // The default two-round solve starts at zero and then uses the full first control sequence.
        const int last_status = backend.solveConvexSubproblem(anchor,raw_u);
        require(planner.calculate(pose,reference,velocity) == last_status,"last round status");
        for (int k = 0; k <= K; ++k) {
            for (int j = 0; j < 3; ++j) {
                near(planner.state(k)[j],backend.state(k)[j],"V3 native velocity");
                if (k < K)
                    near(planner.controlSequence()[k][j],raw_u[k][j],"second round control");
            }
        }
        return 0;
    } catch(const std::exception& error) {
        std::cerr << "FAIL: " << error.what() << '\n';
        return 1;
    }
}
