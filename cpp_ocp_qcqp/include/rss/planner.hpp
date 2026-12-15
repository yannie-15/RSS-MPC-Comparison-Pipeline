#ifndef RSS_PLANNER_HPP
#define RSS_PLANNER_HPP

#include <algorithm>
#include <variant>

#include "rss/detail/hpipm_backend.hpp"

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
    double Q_v[3][3]{{1., 0., 0.}, {0., 1., 0.}, {0., 0., 1.}};
};

// K prediction steps, N wheels. One planner is reused across MPC steps.
template<int K, int N>
class Planner {
public:
    static constexpr int kDefaultOuterIterations = 2;

    explicit Planner(const RobotConfig<N>& config) : backend_(makeBackend(config)) {}

    Planner(const Planner&) = delete;
    Planner& operator=(const Planner&) = delete;
    Planner(Planner&&) = delete;
    Planner& operator=(Planner&&) = delete;

    // Reference rows 0..K are world poses (P6) or body velocities (V3).
    // Return the final round's raw HPIPM status.
    int calculate(
        const double (&current_pose_world)[3],
        const double (&reference)[K + 1][3],
        const double (&current_body_velocity)[3],
        int outer_iterations = kDefaultOuterIterations)
    {
        return std::visit([&](auto& backend) {
            backend.prepareMpcStep(current_pose_world, reference, current_body_velocity);
            double anchor[K][3]{};
            int status = backend.solveConvexSubproblem(anchor, u_);
            for (int round = 1; round < outer_iterations; ++round) {
                for (int k = 0; k < K; ++k) std::copy_n(u_[k], 3, anchor[k]);
                status = backend.solveConvexSubproblem(anchor, u_);
            }
            for (int j = 0; j < 3; ++j)
                next_velocity_[j] = current_body_velocity[j] + u_[0][j];
            return status;
        }, backend_);
    }

    const double* velocity() const noexcept { return next_velocity_; }
    const double (*controlSequence() const noexcept)[3] { return u_; }

    // P6 returns [ex, ey, eyaw, vx, vy, omega]. V3 returns [vx, vy, omega].
    const double* state(int stage) const noexcept
    {
        return std::visit([stage](const auto& backend) { return backend.state(stage); }, backend_);
    }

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

    double u_[K][3]{};
    double next_velocity_[3]{};
};

}  // namespace rss

#endif  // RSS_PLANNER_HPP
