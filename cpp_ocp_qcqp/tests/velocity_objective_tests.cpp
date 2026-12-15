// Independent checks of the actual HPIPM objective, not a duplicate builder.
#include "rss/planner.hpp"
#include <cmath>
#include <iostream>
#include <limits>
#include <random>
#include <stdexcept>
#include <type_traits>

namespace {
constexpr int K = RSS_CPP_PREDICTION_HORIZON, N = 4;
void require(bool value, const char* message) {
    if (!value) throw std::runtime_error(message);
}
void requireRejected(const rss::Planner<K,N>& planner, const char* message) {
    require(!planner.executionDiagnostics().usable && !planner.allIterationsSolved() &&
            planner.diagnostics()[0].status == -1 && !planner.executionRawVelocityAvailable() &&
            std::isnan(planner.velocity()[0]) && std::isnan(planner.controlSequence()[0][0]) &&
            std::isnan(planner.executionRawState()[0][0]), message);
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
        const double Q[3][3]{{300.,0.,0.},{0.,300.,0.},{0.,0.,100.}};
        const double Qv[3][3]{{2.,.3,.1},{.3,1.5,.2},{.1,.2,.7}};
        const double R[3][3]{{.3,.02,0.},{.02,.4,.03},{0.,.03,.5}};
        constexpr double rho=.01;
        rss::detail::HpipmBackend<K,N,3> backend(.01,wheels,Qv,R,5.,15.707963267948966,
            rho,SPEED_ABS);
        require(backend.nativeStateDimension()==3,"velocity backend must be native nx3");
        for(int k=0;k<=K;++k)
            require(backend.nativeDimensions().nx[k]==3,"every velocity stage must have nx3");
        rss::RobotConfig<N> config{};
        require(config.tracking_mode==rss::TrackingMode::Position,"default task must be position");
        for(int i=0;i<3;++i)for(int j=0;j<3;++j)
            require(config.Q_v[i][j]==(i==j ? 1. : 0.),"default velocity weight must be identity");
        config.control_period_s=.01;
        for(int wheel=0;wheel<N;++wheel)for(int j=0;j<2;++j)config.wheel_positions_m[wheel][j]=wheels[wheel][j];
        for(int i=0;i<3;++i)for(int j=0;j<3;++j){config.Q[i][j]=Q[i][j];config.Q_v[i][j]=Qv[i][j];config.R[i][j]=R[i][j];}
        config.max_wheel_speed_mps=5.;config.max_wheel_steering_rate_rad_per_s=15.707963267948966;
        rss::Planner<K,N> position_planner(config);
        auto velocity_config = config;
        velocity_config.tracking_mode=rss::TrackingMode::Velocity;
        rss::Planner<K,N> velocity_planner(velocity_config);
        require(velocity_planner.trackingMode()==rss::TrackingMode::Velocity &&
                velocity_planner.nativeStateDimension()==3,"velocity task must select nx3");
        require(position_planner.trackingMode()==rss::TrackingMode::Position &&
                position_planner.nativeStateDimension()==6,"position task must retain nx6");
        double pose[3]{100.,-200.,.4}, velocity[3]{.7,.03,.1};
        double reference[K+1][3]{}, anchor[K][3]{}, raw_u[K][3]{}, raw_x[K+1][6]{};
        position_planner.calculate(pose,reference,velocity,0);
        requireRejected(position_planner,"zero outer iterations must be rejected");
        velocity_planner.calculate(pose,reference,velocity,velocity_planner.maximumOuterIterations()+1);
        requireRejected(velocity_planner,"excess outer iterations must be rejected");
        // Row zero deliberately differs: it must never enter the objective.
        reference[0][0]=99.; reference[0][1]=-80.; reference[0][2]=30.;
        for(int k=1;k<=K;++k) {
            reference[k][0]=.7+.02*k;
            reference[k][1]=.03+.001*k;
            reference[k][2]=.1+.003*k;
            for(int j=0;j<3;++j) anchor[k-1][j]=.0001*(k+j);
        }
        backend.prepareMpcStep(pose,reference,velocity);
        rss::SolverIterationDiagnostics diagnostic{};
        static_assert(std::is_void_v<decltype(backend.solveConvexSubproblem(anchor,raw_u,raw_x,diagnostic))>);
        backend.solveConvexSubproblem(anchor,raw_u,raw_x,diagnostic);
        double constant=0., proximal_constant=0.;
        for(int k=1;k<=K;++k) constant+=quadratic(reference[k],Qv);
        for(int k=0;k<K;++k) proximal_constant+=rho*squaredNorm(anchor[k]);
        velocity_planner.calculate(pose,reference,velocity);
        near(velocity_planner.referenceObjectiveConstant(),constant,"planner must use configured Q_v");
        near(backend.referenceObjectiveConstant(),constant,"reference constant or stage index");
        near(diagnostic.reference_objective_constant,constant,"diagnostic reference constant");
        near(diagnostic.proximal_objective_constant,proximal_constant,"proximal constant");

        std::mt19937 generator(20261212);
        std::uniform_real_distribution<double> sample(-1.,1.);
        double assembled=constant+proximal_constant, independent=0.;
        for(int k=0;k<=K;++k) {
            double H[9][9]{},g[9]{};
            const int n=backend.copyObjectiveStage(k,H,g),nu=k<K?3:0;
            require(n==nu+3,"native velocity objective must use three state variables");
            double z[9]{};
            for(int j=0;j<n;++j) z[j]=sample(generator);
            // Native variables contain velocity only; pose is derived output.
            for(int i=0;i<n;++i) {
                const bool is_velocity=i>=nu;
                double expected_g=0.;
                if(i<nu) expected_g=-2.*rho*anchor[k][i];
                if(k>0 && is_velocity)
                    for(int j=0;j<3;++j) expected_g-=2.*Qv[i-nu][j]*reference[k][j];
                near(g[i],expected_g,"linear term / predicted reference index");
                for(int j=0;j<n;++j) {
                    double expected_H=0.;
                    if(i<nu && j<nu) expected_H=2.*(R[i][j]+(i==j?rho:0.));
                    if(k>0 && i>=nu && j>=nu)
                        expected_H=2.*Qv[i-nu][j-nu];
                    near(H[i][j],expected_H,"Hessian block / half factor / no pose cost");
                    assembled+=.5*z[i]*H[i][j]*z[j];
                }
                assembled+=g[i]*z[i];
            }
            if(k>0) {
                double error[3]{};
                for(int j=0;j<3;++j) error[j]=z[nu+j]-reference[k][j];
                independent+=quadratic(error,Qv);
            }
            if(k<K) {
                double increment[3]{z[0],z[1],z[2]},delta[3]{};
                for(int j=0;j<3;++j) delta[j]=increment[j]-anchor[k][j];
                independent+=quadratic(increment,R)+rho*squaredNorm(delta);
            }
            for(int trial=0;trial<100;++trial) {
                double v[9]{}, form=0.;
                for(int i=0;i<n;++i) v[i]=sample(generator);
                for(int i=0;i<n;++i) for(int j=0;j<n;++j) form+=v[i]*H[i][j]*v[j];
                require(form>=-1e-12,"Hessian convexity");
            }
        }
        near(assembled,independent,"complete quadratic objective including constants");
        double unused_H[9][9]{}, unused_g[9]{};
        require(backend.copyObjectiveStage(-1,unused_H,unused_g)==0 &&
                backend.copyObjectiveStage(K+1,unused_H,unused_g)==0,"out-of-range objective stage");

        // Task diagnostic independently evaluated from physical rollout, with
        // the unchanged frozen-current-yaw dynamics and no proximal penalty.
        double expected_task=0., expected_proximal=0., nu[3]{velocity[0],velocity[1],velocity[2]};
        for(int k=0;k<K;++k) {
            double error[3]{},delta[3]{};
            for(int j=0;j<3;++j) {
                nu[j]+=raw_u[k][j];
                error[j]=nu[j]-reference[k+1][j];
                delta[j]=raw_u[k][j]-anchor[k][j];
            }
            expected_task+=quadratic(error,Qv)+quadratic(raw_u[k],R);
            expected_proximal+=rho*squaredNorm(delta);
        }
        require(diagnostic.solution_finite,"objective test native solution finite");
        near(diagnostic.task_cost,expected_task,"independent physical task cost");
        near(diagnostic.proximal_cost,expected_proximal,"separate proximal cost");

        // Malformed objectives and non-finite references are rejected before
        // execution; these checks do not change physical tolerances.
        const auto checkInvalidConfig = [&](const rss::RobotConfig<N>& invalid, const char* message) {
            rss::Planner<K,N> bad(invalid);
            bad.calculate(pose,reference,velocity);
            requireRejected(bad,message);
        };
        auto invalid = velocity_config;
        invalid.Q_v[0][1]=invalid.Q_v[1][0]=2.;
        checkInvalidConfig(invalid,"indefinite Q_v must be rejected");
        invalid = velocity_config;
        invalid.R[0][1]=1.;
        checkInvalidConfig(invalid,"asymmetric R must be rejected");
        invalid = velocity_config;
        invalid.tracking_mode=static_cast<rss::TrackingMode>(99);
        checkInvalidConfig(invalid,"unknown tracking mode must be rejected");

        require(velocity_planner.executionDiagnostics().usable && velocity_planner.diagnostics()[0].status>=0,
                "expected a usable step before the invalid reference");
        const double saved = reference[K][1];
        reference[K][1]=std::numeric_limits<double>::quiet_NaN();
        velocity_planner.calculate(pose,reference,velocity);
        requireRejected(velocity_planner,"non-finite reference must clear the previous execution");
        reference[K][1]=saved;
        const double invalid_input[3]{0.,0.,std::numeric_limits<double>::infinity()};
        velocity_planner.calculate(invalid_input,reference,velocity);
        requireRejected(velocity_planner,"non-finite pose must be rejected");
        velocity_planner.calculate(pose,reference,invalid_input);
        requireRejected(velocity_planner,"non-finite velocity must be rejected");
        velocity_planner.calculate(pose,reference,velocity);
        require(velocity_planner.executionDiagnostics().usable && velocity_planner.diagnostics()[0].status>=0,
                "planner must recover after invalid input");
        std::cout << "PASS: HPIPM Q/R/q/r, stage 1..K indexing, half factor, reference/proximal constants, native nx3, rejected nx6 velocity, convexity, independent task cost\n";
        return 0;
    } catch(const std::exception& error) {
        std::cerr << "FAIL: " << error.what() << '\n';
        return 1;
    }
}
