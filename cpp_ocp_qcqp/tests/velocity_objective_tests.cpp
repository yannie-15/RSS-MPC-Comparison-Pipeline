// Independent checks of the actual HPIPM objective, not a duplicate builder.
#include "rss/planner.hpp"
#include "rss/pipeline_bridge.h"
#include <cmath>
#include <iostream>
#include <random>
#include <stdexcept>

namespace {
constexpr int K = RSS_CPP_HORIZON, N = RSS_CPP_WHEEL_COUNT;
void require(bool value, const char* message) {
    if (!value) throw std::runtime_error(message);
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
        rss::detail::HpipmBackend<K,N,3> backend(.01,wheels,Q,R,5.,15.707963267948966,
            rho,0.,0,SPEED_ABS,rss::TrackingMode::Velocity,Qv);
        require(backend.nativeStateDimension()==3,"velocity backend must be native nx3");
        for(int k=0;k<=K;++k)
            require(backend.nativeDimensions().nx[k]==3,"every velocity stage must have nx3");
        // A six-state velocity backend is deliberately unavailable. This tests
        // the constructor itself, not just the removal of a CLI selector.
        bool old_velocity_rejected=false, wrong_position_rejected=false;
        try {
            rss::detail::HpipmBackend<K,N,6> removed(.01,wheels,Q,R,5.,15.707963267948966,
                rho,0.,0,SPEED_ABS,rss::TrackingMode::Velocity,Qv);
        } catch(const std::invalid_argument&) { old_velocity_rejected=true; }
        try {
            rss::detail::HpipmBackend<K,N,3> wrong(.01,wheels,Q,R,5.,15.707963267948966,
                rho,0.,0,SPEED_ABS,rss::TrackingMode::Position,Qv);
        } catch(const std::invalid_argument&) { wrong_position_rejected=true; }
        require(old_velocity_rejected,"six-state velocity construction must be rejected");
        require(wrong_position_rejected,"three-state position construction must be rejected");
        rss::RobotConfig<N> config{};
        config.control_period_s=.01;
        for(int wheel=0;wheel<N;++wheel)for(int j=0;j<2;++j)config.wheel_positions_m[wheel][j]=wheels[wheel][j];
        for(int i=0;i<3;++i)for(int j=0;j<3;++j){config.Q[i][j]=Q[i][j];config.Q_v[i][j]=Qv[i][j];config.R[i][j]=R[i][j];}
        config.max_wheel_speed_mps=5.;config.max_wheel_steering_rate_rad_per_s=15.707963267948966;
        config.tracking_mode=rss::TrackingMode::Velocity;
        rss::Planner<K,N> velocity_planner(config);
        require(velocity_planner.nativeStateDimension()==3,"task selector must automatically choose nx3 for velocity");
        config.tracking_mode=rss::TrackingMode::Position;
        rss::Planner<K,N> position_planner(config);
        require(position_planner.nativeStateDimension()==6,"position task must retain nx6");
        double pose[3]{100.,-200.,.4}, velocity[3]{.7,.03,.1};
        double reference[K+1][3]{}, anchor[K][3]{}, raw_u[K][3]{}, raw_x[K+1][6]{};
        // Row zero deliberately differs: it must never enter the objective.
        reference[0][0]=99.; reference[0][1]=-80.; reference[0][2]=30.;
        for(int k=1;k<=K;++k) {
            reference[k][0]=.7+.02*k;
            reference[k][1]=.03+.001*k;
            reference[k][2]=.1+.003*k;
            for(int j=0;j<3;++j) anchor[k-1][j]=.0001*(k+j);
        }
        backend.prepareVelocityMpcStep(pose,reference,velocity);
        rss::SolverIterationDiagnostics diagnostic{};
        backend.solveConvexSubproblem(anchor,raw_u,raw_x,diagnostic);
        double constant=0., proximal_constant=0.;
        for(int k=1;k<=K;++k) constant+=quadratic(reference[k],Qv);
        for(int k=0;k<K;++k) proximal_constant+=rho*quadratic(anchor[k],rss::kDefaultVelocityCost);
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
                independent+=quadratic(increment,R)+rho*quadratic(delta,rss::kDefaultVelocityCost);
            }
            for(int trial=0;trial<100;++trial) {
                double v[9]{}, form=0.;
                for(int i=0;i<n;++i) v[i]=sample(generator);
                for(int i=0;i<n;++i) for(int j=0;j<n;++j) form+=v[i]*H[i][j]*v[j];
                require(form>=-1e-12,"Hessian convexity");
            }
        }
        near(assembled,independent,"complete quadratic objective including constants");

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
            expected_proximal+=rho*quadratic(delta,rss::kDefaultVelocityCost);
        }
        require(diagnostic.solution_finite,"objective test native solution finite");
        near(diagnostic.task_cost,expected_task,"independent physical task cost");
        near(diagnostic.proximal_cost,expected_proximal,"separate proximal cost");

        // Malformed objectives and non-finite references are rejected before
        // execution; these checks do not change physical tolerances.
        double indefinite[3][3]{{1.,2.,0.},{2.,1.,0.},{0.,0.,1.}};
        bool rejected=false;
        try { rss::validateVelocityWeight(indefinite); } catch(const std::invalid_argument&) { rejected=true; }
        require(rejected,"indefinite objective rejection");
        reference[2][1]=std::numeric_limits<double>::quiet_NaN(); rejected=false;
        try { backend.prepareVelocityMpcStep(pose,reference,velocity); }
        catch(const std::invalid_argument&) { rejected=true; }
        require(rejected,"non-finite reference rejection");
        std::cout << "PASS: HPIPM Q/R/q/r, stage 1..K indexing, half factor, reference/proximal constants, native nx3, rejected nx6 velocity, convexity, independent task cost\n";
        return 0;
    } catch(const std::exception& error) {
        std::cerr << "FAIL: " << error.what() << '\n';
        return 1;
    }
}
