#include "rss/position_planner.hpp"
#include "rss/velocity_planner.hpp"

#include <algorithm>
#include <cmath>
#include <iostream>
#include <string_view>

static int printResult(std::string_view task, const float* velocity)
{
    std::cout << "{\"tracking_mode\":\"" << task << "\",\"body_velocity\":";
    if (!std::isfinite(velocity[0]) || !std::isfinite(velocity[1]) || !std::isfinite(velocity[2])) {
        std::cout << "null}\n";
        return 1;
    }
    std::cout << '[' << velocity[0] << ',' << velocity[1] << ',' << velocity[2] << "]}\n";
    return 0;
}

int main(int argc, char** argv)
{
    const std::string_view task = argc == 3 ? argv[2] : "position";
    if (argc != 1 && (argc != 3 || std::string_view(argv[1]) != "--tracking-mode" ||
                      (task != "position" && task != "velocity"))) {
        std::cerr << "Usage: rss_ocp_qcqp_demo [--tracking-mode position|velocity]\n";
        return 2;
    }
    constexpr int K = RSS_CPP_PREDICTION_HORIZON, N = 4;
    rss::RobotConfig<N> config{
        0.01F,
        {{ 0.3275F,  0.1675F}, {-0.3275F,  0.1675F},
         {-0.3275F, -0.1675F}, { 0.3275F, -0.1675F}}
    };
    config.Q[0][0] = 30.0F;
    config.Q[1][1] = 30.0F;
    config.Q[2][2] = 1.0F;
    config.R[0][0] = 0.3F;
    config.R[1][1] = 0.3F;
    config.R[2][2] = 0.3F;
    config.max_wheel_speed_mps = 5.0F;
    config.max_wheel_steering_rate_rad_per_s = 15.7079632679F;

    const float current_pose_world[3]{2.0F, -1.0F, 0.7F};
    float current_body_velocity[3]{};
    float reference[K + 1][3]{};

    if (task == "velocity") {
        // Body-frame target [vx, vy, omega].
        current_body_velocity[0] = 0.5F;
        for (auto& row : reference) row[0] = 1.0F;
        rss::VelocityPlanner<K, N> planner(config);
        planner.calculate(current_pose_world, reference, current_body_velocity);
        return printResult(task, planner.velocity());
    }

    // Stationary world-frame target [x, y, yaw].
    for (auto& row : reference) std::copy_n(current_pose_world, 3, row);
    rss::PositionPlanner<K, N> planner(config);
    planner.calculate(current_pose_world, reference, current_body_velocity);
    return printResult(task, planner.velocity());
}
