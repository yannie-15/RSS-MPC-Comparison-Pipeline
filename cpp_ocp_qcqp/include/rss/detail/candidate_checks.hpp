#ifndef RSS_DETAIL_CANDIDATE_CHECKS_HPP
#define RSS_DETAIL_CANDIDATE_CHECKS_HPP

#include <algorithm>
#include <cmath>
#include <initializer_list>
#include <limits>
#include "rss/tracking.hpp"

namespace rss::detail {

struct CandidateCheckResult {
    bool finite{}; // Physical inputs, trajectories and execution-hard calculations.
    bool model_feasible{};
    bool convex_finite{}; // Diagnostic/anchor calculations, separate from execution.
    bool convex_feasible{};
    bool actuator_feasible{};
    bool passed{}; // Execution: original model, state consistency and actuators.
    bool anchor_feasible{}; // Execution checks plus the current RSS convex subset.
    double dynamics_residual{};
    double wheel_violation{};
    double cone_violation{};
    double convex_steering_violation{};
    double convex_wheel_violation{};
    double max_first_steering_rate{};
    double true_cost{}; // Quality diagnostic; not an execution eligibility gate.
};

template<int K, int N>
class CandidateChecks {
    static_assert(K > 0 && N > 0);

public:
    CandidateChecks(
        double dt,
        const double (&wheels)[N][2],
        const double (&Q)[3][3],
        const double (&R)[3][3],
        double vmax,
        double phidotmax,
        TrackingMode tracking_mode = TrackingMode::Position)
        : dt_(dt), vmax_(vmax), phidotmax_(phidotmax), tracking_mode_(tracking_mode)
    {
        for (int n = 0; n < N; ++n)
            std::copy_n(wheels[n], 2, wheels_[n]);
        for (int j = 0; j < 3; ++j) {
            std::copy_n(Q[j], 3, Q_[j]);
            std::copy_n(R[j], 3, R_[j]);
        }
    }

    void setVelocityReference(const double (&reference)[K + 1][3])
    {
        for (int k = 0; k <= K; ++k)
            std::copy_n(reference[k], 3, velocity_reference_[k]);
    }

    void prepareMpcStep(
        const double (&pose)[3],
        const double (&reference)[K + 1][3],
        const double (&initial_velocity)[3])
    {
        std::copy_n(pose, 3, pose_);
        std::copy_n(initial_velocity, 3, initial_velocity_);
        for (int k = 0; k <= K; ++k)
            std::copy_n(reference[k], 3, reference_[k]);
    }

    void rebuild(
        const double (&u)[K][3],
        double (&states)[K + 1][6]) const
    {
        for (int j = 0; j < 3; ++j) {
            states[0][j] = pose_[j] - reference_[0][j];
            states[0][j + 3] = initial_velocity_[j];
        }
        const double c = std::cos(pose_[2]);
        const double s = std::sin(pose_[2]);
        const double rotation[3][3]{{c, -s, 0.}, {s, c, 0.}, {0., 0., 1.}};
        for (int k = 0; k < K; ++k) {
            for (int j = 0; j < 3; ++j) {
                double position = states[k][j];
                for (int m = 0; m < 3; ++m)
                    position += dt_ * rotation[j][m] * states[k][m + 3];
                states[k + 1][j] = position + reference_[k][j] - reference_[k + 1][j];
                states[k + 1][j + 3] = states[k][j + 3] + u[k][j];
            }
        }
    }

    // Compatibility pose is derived from native velocity states, never
    // presented as a pose returned by the three-state solver.
    void composeVelocityState(
        const double (&raw_velocity)[K + 1][3],
        double (&states)[K + 1][6]) const
    {
        for (int k = 0; k <= K; ++k)
            for (int j = 0; j < 3; ++j) states[k][j + 3] = raw_velocity[k][j];
        for (int j = 0; j < 3; ++j) states[0][j] = pose_[j] - reference_[0][j];
        const double c = std::cos(pose_[2]), s = std::sin(pose_[2]);
        const double rotation[3][3]{{c,-s,0.},{s,c,0.},{0.,0.,1.}};
        for (int k = 0; k < K; ++k)
            for (int j = 0; j < 3; ++j) {
                double position = states[k][j];
                for (int m = 0; m < 3; ++m)
                    position += dt_ * rotation[j][m] * raw_velocity[k][m];
                states[k+1][j] = position + reference_[k][j] - reference_[k+1][j];
            }
    }

    double cost(
        const double (&u)[K][3],
        const double (&states)[K + 1][6]) const
    {
        double result = 0.;
        for (int k = 0; k < K; ++k) {
            for (int j = 0; j < 3; ++j) {
                for (int m = 0; m < 3; ++m) {
                    const double ej = tracking_mode_ == TrackingMode::Velocity
                        ? states[k + 1][j + 3] - velocity_reference_[k + 1][j]
                        : states[k + 1][j];
                    const double em = tracking_mode_ == TrackingMode::Velocity
                        ? states[k + 1][m + 3] - velocity_reference_[k + 1][m]
                        : states[k + 1][m];
                    result += ej * Q_[j][m] * em;
                    result += u[k][j] * R_[j][m] * u[k][m];
                }
            }
        }
        return result;
    }

    CandidateCheckResult evaluate(
        const double (&u)[K][3],
        const double (&raw_states)[K + 1][6],
        const double (&anchor)[K][3],
        double (&states)[K + 1][6],
        double native_dynamics_residual = 0.) const
    {
        CandidateCheckResult out{};
        out.true_cost = std::numeric_limits<double>::quiet_NaN();
        if (!std::isfinite(native_dynamics_residual)) return out;
        out.dynamics_residual = native_dynamics_residual;
        if (!std::isfinite(dt_) || dt_ <= 0. || !std::isfinite(vmax_) ||
            vmax_ <= 0. || !std::isfinite(phidotmax_) || phidotmax_ < 0.) return out;
        bool zero_control = true;
        bool convex_finite = true;
        for (int k = 0; k < K; ++k) {
            for (int j = 0; j < 3; ++j) {
                if (!std::isfinite(u[k][j])) return out;
                convex_finite = convex_finite && std::isfinite(anchor[k][j]);
                zero_control = zero_control && u[k][j] == 0.;
            }
        }
        rebuild(u, states);
        for (int k = 0; k <= K; ++k) {
            for (int j = 0; j < 6; ++j) {
                if (!std::isfinite(raw_states[k][j]) || !std::isfinite(states[k][j])) return out;
                const double residual = std::abs(raw_states[k][j] - states[k][j]);
                if (!std::isfinite(residual)) return out;
                out.dynamics_residual = std::max(out.dynamics_residual, residual);
            }
        }
        // Cost is recorded independently of hard-constraint eligibility.
        out.true_cost = cost(u, states);
        double anchor_velocity[3]{};
        std::copy_n(initial_velocity_, 3, anchor_velocity);
        const double steering_sine = std::sin(dt_ * phidotmax_);
        const double steering_cosine = std::cos(dt_ * phidotmax_);
        const double st = steering_sine, ct = steering_cosine;
        const double vmax_squared = vmax_ * vmax_;
        convex_finite = convex_finite && std::isfinite(vmax_squared);
        bool actuators = true;
        for (int k = 0; k < K; ++k) {
            double next_anchor_velocity[3]{};
            for (int j = 0; j < 3; ++j) {
                next_anchor_velocity[j] = anchor_velocity[j] + anchor[k][j];
                convex_finite = convex_finite && std::isfinite(next_anchor_velocity[j]);
            }
            for (int n = 0; n < N; ++n) {
                const double dx = wheels_[n][0], dy = wheels_[n][1];
                const double ax = states[k][3] - dy * states[k][5];
                const double ay = states[k][4] + dx * states[k][5];
                const double bx = states[k + 1][3] - dy * states[k + 1][5];
                const double by = states[k + 1][4] + dx * states[k + 1][5];
                const double ahx = anchor_velocity[0] - dy * anchor_velocity[2];
                const double ahy = anchor_velocity[1] + dx * anchor_velocity[2];
                const double bhx = next_anchor_velocity[0] - dy * next_anchor_velocity[2];
                const double bhy = next_anchor_velocity[1] + dx * next_anchor_velocity[2];
                const double old_speed = std::hypot(ax, ay);
                const double speed = std::hypot(bx, by);
                const double dot = ax * bx + ay * by;
                const double cross = ax * by - ay * bx;
                const double speed_squared = bx * bx + by * by;
                const double cone = ct * std::abs(cross) - st * dot;
                if (!std::isfinite(old_speed) || !std::isfinite(speed) ||
                    !std::isfinite(dot) || !std::isfinite(cross) ||
                    !std::isfinite(cone)) return out;
                out.wheel_violation = std::max(out.wheel_violation, speed - vmax_);
                const double squared_excess = speed_squared - vmax_squared;
                convex_finite = convex_finite && std::isfinite(squared_excess);
                if (std::isfinite(squared_excess))
                    out.convex_wheel_violation = std::max(
                        out.convex_wheel_violation, squared_excess);
                out.cone_violation = std::max(out.cone_violation, cone);
                for (double direction : {-1., 1.}) {
                    const double ell_x = ax + st * bx - direction * ct * by;
                    const double ell_y = ay + direction * ct * bx + st * by;
                    const double ell_hat_x = ahx + st * bhx - direction * ct * bhy;
                    const double ell_hat_y = ahy + direction * ct * bhx + st * bhy;
                    const double dx_ell = ell_x - ell_hat_x;
                    const double dy_ell = ell_y - ell_hat_y;
                    const double tightened = -st * dot + direction * ct * cross
                        + .5 * (dx_ell * dx_ell + dy_ell * dy_ell);
                    convex_finite = convex_finite && std::isfinite(tightened);
                    if (std::isfinite(tightened))
                        out.convex_steering_violation = std::max(
                            out.convex_steering_violation, tightened);
                }
                if (k == 0) {
                    if (old_speed <= 1e-12 || speed <= 1e-12) {
                        actuators = actuators && zero_control;
                    } else {
                        const double rate = std::abs(std::atan2(cross, dot)) / dt_;
                        if (!std::isfinite(rate)) return out;
                        out.max_first_steering_rate = std::max(out.max_first_steering_rate, rate);
                        actuators = actuators && rate <= phidotmax_ * (1. + 1e-6);
                    }
                    actuators = actuators && speed <= vmax_ * (1. + 1e-6);
                }
            }
            std::copy_n(next_anchor_velocity, 3, anchor_velocity);
        }
        out.finite = true;
        out.model_feasible = out.dynamics_residual <= 1e-8 &&
            out.wheel_violation <= 1e-5 && out.cone_violation <= 1e-6;
        out.convex_finite = convex_finite;
        if (!convex_finite) {
            out.convex_steering_violation = std::numeric_limits<double>::quiet_NaN();
            out.convex_wheel_violation = std::numeric_limits<double>::quiet_NaN();
        }
        out.convex_feasible = convex_finite && out.convex_steering_violation <= 1e-8 &&
            out.convex_wheel_violation <= 1e-8;
        out.actuator_feasible = actuators;
        out.passed = out.model_feasible && out.actuator_feasible;
        out.anchor_feasible = out.passed && out.convex_feasible;
        return out;
    }
private:
    double dt_{}, vmax_{}, phidotmax_{};
    double wheels_[N][2]{};
    double Q_[3][3]{}, R_[3][3]{};
    double pose_[3]{}, reference_[K + 1][3]{}, initial_velocity_[3]{};
    TrackingMode tracking_mode_{TrackingMode::Position};
    double velocity_reference_[K + 1][3]{};
};

} // namespace rss::detail

#endif
