#include "rss/planner.hpp"

#include <algorithm>
#include <iostream>
#include <string>

int main(int argc, char** argv)
{
    constexpr int kHorizon = RSS_CPP_PREDICTION_HORIZON;
    constexpr int N = 4;
    rss::RobotConfig<N> config{};
    for (int i = 1; i < argc; ++i) {
        const std::string option(argv[i]);
        if (option == "--tracking-mode" && i+1 < argc) {
            const std::string value(argv[++i]);
            if (value == "velocity") config.tracking_mode = rss::TrackingMode::Velocity;
            else if (value == "position") config.tracking_mode = rss::TrackingMode::Position;
            else { std::cerr << "Unknown tracking mode\n"; return 2; }
        } else if (option == "--hpipm-mode" && i+1 < argc) {
            const std::string value(argv[++i]);
            if (value == "speed_abs") config.solver_mode = SPEED_ABS;
            else if (value == "robust") config.solver_mode = ROBUST;
            else if (value == "speed") config.solver_mode = SPEED;
            else if (value == "balance") config.solver_mode = BALANCE;
            else { std::cerr << "Unknown HPIPM mode\n"; return 2; }
        } else {
            std::cerr << "Usage: rss_ocp_qcqp_demo [--tracking-mode position|velocity] [--hpipm-mode speed_abs|robust|speed|balance]\n";
            return 2;
        }
    }
    config.wheel_positions_m[0][0] = 0.3275F;
    config.wheel_positions_m[0][1] = 0.1675F;
    config.wheel_positions_m[1][0] = -0.3275F;
    config.wheel_positions_m[1][1] = 0.1675F;
    config.wheel_positions_m[2][0] = -0.3275F;
    config.wheel_positions_m[2][1] = -0.1675F;
    config.wheel_positions_m[3][0] = 0.3275F;
    config.wheel_positions_m[3][1] = -0.1675F;
    config.control_period_s = 0.01F;
    config.Q[0][0] = 30.0F;
    config.Q[1][1] = 30.0F;
    config.Q[2][2] = 1.0F;
    config.R[0][0] = 0.3F;
    config.R[1][1] = 0.3F;
    config.R[2][2] = 0.3F;
    config.max_wheel_speed_mps = 5.0F;
    config.max_wheel_steering_rate_rad_per_s = 15.7079632679F;

    rss::Planner<kHorizon, N> planner(config);
    double current_pose_world[3]{2.0F, -1.0F, 0.7F};
    double current_body_velocity[3]{};
    double reference[kHorizon + 1][3]{};

    if (config.tracking_mode == rss::TrackingMode::Velocity) {
        // Body-frame target [vx, vy, omega].
        current_body_velocity[0] = .5;
        for (auto& row : reference) row[0] = 1.;
    } else {
        // Stationary world-frame target [x, y, yaw].
        for (auto& row : reference) std::copy_n(current_pose_world, 3, row);
    }
    // The demo requests three RSS rounds. Omit the last argument for the default two.
    planner.calculate(current_pose_world, reference, current_body_velocity, 3);

    // First predicted body velocity [vx, vy, yaw_rate]. The pointer remains
    // valid until planner is destroyed and is updated by the next call.
    const double* velocity = planner.velocity();
    const auto& execution = planner.executionDiagnostics();
    std::cout << "{\"tracking_mode\":\""
              << (config.tracking_mode == rss::TrackingMode::Velocity ? "velocity" : "position")
              << "\",\"native_state_dimension\":" << planner.nativeStateDimension()
              << ",\"usable\":" << (execution.usable ? "true" : "false")
              << ",\"hpipm_status\":" << execution.status
              << ",\"body_velocity\":[" << velocity[0] << ',' << velocity[1] << ',' << velocity[2] << ']'
              << ",\"native_nx\":[";
    const auto& dimensions = planner.nativeDimensions();
    for (int k = 0; k <= kHorizon; ++k) {
        if (k) std::cout << ',';
        std::cout << dimensions.nx[k];
    }
    std::cout << "]}\n";
    return execution.usable ? 0 : 1;
}
