#ifndef RSS_PLANNER_HPP
#define RSS_PLANNER_HPP

#include <algorithm>
#include <variant>

#include "rss/detail/hpipm_backend.hpp"
#include "rss/detail/input_checks.hpp"
#include "rss/detail/inspection.hpp"

namespace rss {

// Selected once at construction, independently of the HPIPM solver mode.
enum class TrackingMode { Position, Velocity };

template<int N>
struct RobotConfig {
    double control_period_s{};

    // Wheel positions [x, y] in the robot body frame, relative to the
    // rotation center. Keep RobotConfig alive and unchanged for the complete
    // Planner lifetime because the Backend retains a non-owning view.
    double wheel_positions_m[N][2]{};

    // World-frame pose-error and body-frame control-increment weights.
    double Q[3][3]{};
    double R[3][3]{};

    double max_wheel_speed_mps{};
    double max_wheel_steering_rate_rad_per_s{};

    double proximal_weight{0.01};
    hpipm_mode solver_mode{SPEED_ABS};

    TrackingMode tracking_mode{TrackingMode::Position};
    // Body-frame [vx (m/s), vy (m/s), yaw rate (rad/s)] weights.
    // Identity is a functional default, not a tuned robot-performance choice.
    double Q_v[3][3]{{1., 0., 0.}, {0., 1., 0.}, {0., 0., 1.}};
};

// The only public behavior object. Construct it once and reuse it every MPC
// step. K is the prediction horizon and N is the wheel count.
template<int K, int N>
class Planner : public detail::PlannerInspection<Planner<K, N>> {
    friend class detail::PlannerInspection<Planner<K, N>>;

public:
    static constexpr int kDefaultOuterIterations = 2;
    static constexpr int kMaximumOuterIterations = 3;

    explicit Planner(const RobotConfig<N>& config)
        : backend_(makeBackend(config)), config_valid_(detail::validTrackingConfig(config))
    {
    }

    Planner(const Planner&) = delete;
    Planner& operator=(const Planner&) = delete;
    Planner(Planner&&) = delete;
    Planner& operator=(Planner&&) = delete;

    // The configured tracking mode determines the meaning of each row at t0+k*dt.
    // P6 uses world poses [x, y, yaw]. V3 tracks body velocities [vx, vy, omega]
    // at stages 1..K. The final solver output has no post-solve constraint gate.
    void calculate(
        const double (&current_pose_world)[3],
        const double (&reference)[K + 1][3],
        const double (&current_body_velocity)[3],
        int outer_iterations = kDefaultOuterIterations)
    {
        if (!config_valid_ || !detail::validStep<kMaximumOuterIterations>(
                outer_iterations, current_pose_world, reference, current_body_velocity))
            return invalidateStep();

        std::visit([&](auto& backend) {
            step_.prepare_seconds = detail::measureSeconds([&] {
                backend.prepareMpcStep(current_pose_world, reference, current_body_velocity);
            });

            for (auto& stage : u_hat_) std::fill_n(stage, 3, 0.);
            int attempted = 0;
            while (attempted < outer_iterations) {
                auto& round = step_.rounds[attempted++];
                backend.solveConvexSubproblem(u_hat_, u_, x_, round);
                // A finite control defines the next anchor regardless of HPIPM status.
                if (attempted == outer_iterations || !round.accepted) break;
                for (int k = 0; k < K; ++k) std::copy_n(u_[k], 3, u_hat_[k]);
            }
            step_.finish(attempted, outer_iterations, current_body_velocity, u_[0]);
        }, backend_);
    }

    TrackingMode trackingMode() const noexcept
    {
        return std::holds_alternative<detail::HpipmBackend<K, N, 3>>(backend_)
            ? TrackingMode::Velocity : TrackingMode::Position;
    }

    // As in control_RSS.m, nu_1 = current_body_velocity + u[0]. The returned
    // pointer remains valid for this Planner's lifetime and is updated by the
    // next calculate() call.
    const double* velocity() const noexcept
    {
        return step_.next_velocity;
    }

    const double (*controlSequence() const noexcept)[3]
    {
        return u_;
    }

    const double (*stateSequence() const noexcept)[6]
    {
        return x_;
    }

    // A rejected call, including at the C boundary, must not reuse a previous command.
    void invalidateStep() noexcept { step_.invalidate(backend_, u_hat_, u_, x_); }

private:
    std::variant<detail::HpipmBackend<K, N, 6>, detail::HpipmBackend<K, N, 3>> backend_;

    static auto makeBackend(const RobotConfig<N>& config)
    {
        const auto make = [&](auto backend_type, const double (&weight)[3][3]) {
            return decltype(backend_)(backend_type, config.control_period_s,
                config.wheel_positions_m, weight, config.R, config.max_wheel_speed_mps,
                config.max_wheel_steering_rate_rad_per_s, config.proximal_weight,
                config.solver_mode);
        };
        if (config.tracking_mode == TrackingMode::Velocity)
            return make(std::in_place_type<detail::HpipmBackend<K, N, 3>>, config.Q_v);
        return make(std::in_place_type<detail::HpipmBackend<K, N, 6>>, config.Q);
    }

    // Algorithm 1 outer-loop anchor u_hat and current solution u.
    double u_hat_[K][3]{};
    double u_[K][3]{};
    double x_[K + 1][6]{};
    detail::StepDiagnostics<kMaximumOuterIterations> step_;
    const bool config_valid_;
};

}  // namespace rss

#endif  // RSS_PLANNER_HPP
