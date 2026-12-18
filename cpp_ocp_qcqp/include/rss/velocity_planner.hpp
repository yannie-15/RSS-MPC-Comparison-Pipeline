#ifndef RSS_VELOCITY_PLANNER_HPP
#define RSS_VELOCITY_PLANNER_HPP

#include "rss/detail/velocity_backend.hpp"

#include <functional>
#include <limits>
#include <utility>

namespace rss {

#ifndef RSS_ROBOT_CONFIG_DEFINED
#define RSS_ROBOT_CONFIG_DEFINED
// Planners borrow a configuration that stays alive and unchanged during use.
template<int N>
struct RobotConfig {
    float control_period_s{};
    float wheel_positions_m[N][2]{};  // Body-frame [x, y] in m.
    float Q[3][3]{};                  // World pose error.
    float Q_v[3][3]{{1.F, 0.F, 0.F}, {0.F, 1.F, 0.F}, {0.F, 0.F, 1.F}};
    float R[3][3]{};                  // Body velocity increments.
    float max_wheel_speed_mps{};
    float max_wheel_steering_rate_rad_per_s{};
    float proximal_weight{0.01F};
};
#endif

template<int K, int N>
class VelocityPlanner {
public:
    // Single-argument calculate() requires a source that writes [vx, vy, omega].
    explicit VelocityPlanner(const RobotConfig<N>& config,
                             std::function<void(float (&)[3])> source = {})
        : backend_(config), velocity_source_(std::move(source)) {}
    VelocityPlanner(RobotConfig<N>&&, std::function<void(float (&)[3])> = {}) = delete;

    // Rows 0..K correspond to t0..t0+K*dt. Both RSS rounds use the same measurement.
    void calculate(const float (&reference)[K + 1][3])
    {
        float measured[3];
        std::fill_n(measured, 3, std::numeric_limits<float>::quiet_NaN());
        velocity_source_(measured);
        calculate(reference, measured);
    }

    // Explicit measurements from the simulation bridge bypass the bound source.
    void calculate(const float (&reference)[K + 1][3], const float (&velocity)[3])
    {
        backend_.prepareMpcStep(reference);
        backend_.solveRss(velocity, u_);
        for (int j = 0; j < 3; ++j)
            next_velocity_[j] = velocity[j] + u_[0][j];
    }

    const float* velocity() const noexcept { return next_velocity_; }

protected:
    detail::VelocityBackend<K, N> backend_;
    float u_[K][3]{};

private:
    std::function<void(float (&)[3])> velocity_source_;
    float next_velocity_[3]{};
};

}  // namespace rss

#endif  // RSS_VELOCITY_PLANNER_HPP
