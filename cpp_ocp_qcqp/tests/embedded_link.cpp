// Compile and link each planner alone. No board startup, drivers or actuation.
#include <cmath>
#ifdef RSS_CHECK_position
#include "rss/position_planner.hpp"
#else
#include "rss/velocity_planner.hpp"
#endif

int main()
{
    constexpr int K = RSS_CPP_PREDICTION_HORIZON, N = 4;
    rss::RobotConfig<N> config{};
    config.control_period_s = 0.01F;
    config.max_wheel_speed_mps = 5.F;
    config.max_wheel_steering_rate_rad_per_s = 15.707963F;
    for (int i = 0; i < 3; ++i) {
        config.Q[i][i] = 1.F;
        config.R[i][i] = 0.3F;
    }
    const float velocity[3]{}, reference[K + 1][3]{};
#ifdef RSS_CHECK_position
    rss::PositionPlanner<K, N> planner(config);
    const float pose[3]{};
    planner.calculate(pose, reference, velocity);
#else
    rss::VelocityPlanner<K, N> planner(config);
    planner.calculate(reference, velocity);
#endif
    return std::isfinite(planner.velocity()[0]) ? 0 : 1;
}
