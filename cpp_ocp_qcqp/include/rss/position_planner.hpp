#ifndef RSS_POSITION_PLANNER_HPP
#define RSS_POSITION_PLANNER_HPP

#include "rss/detail/position_backend.hpp"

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
class PositionPlanner {
public:
    explicit PositionPlanner(const RobotConfig<N>& config) : backend_(config) {}
    PositionPlanner(RobotConfig<N>&&) = delete;

    // World pose reference [x, y, yaw]. Rows 0..K correspond to t0..t0+K*dt.
    void calculate(const float (&pose)[3], const float (&reference)[K + 1][3],
                   const float (&velocity)[3], int outer_iterations = 2)
    {
        backend_.prepareMpcStep(pose, reference);
        for (auto& increment : u_) std::fill_n(increment, 3, 0.F);
        for (int round = 0; round < outer_iterations; ++round)
            backend_.solveConvexSubproblem(velocity, u_);
        for (int j = 0; j < 3; ++j)
            next_velocity_[j] = velocity[j] + u_[0][j];
    }

    const float* velocity() const noexcept { return next_velocity_; }

protected:
    detail::PositionBackend<K, N> backend_;
    float u_[K][3]{};

private:
    float next_velocity_[3]{};
};

}  // namespace rss

#endif  // RSS_POSITION_PLANNER_HPP
