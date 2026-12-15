#include "rss/pipeline_bridge.h"

#include <cmath>

namespace {

bool nearlyEqual(double actual, double expected, double tolerance = 2.0e-4)
{
    return std::isfinite(actual) && std::isfinite(expected) &&
           std::fabs(actual - expected) <=
           tolerance * (1.0 + std::fmax(std::fabs(actual), std::fabs(expected)));
}

RssCppConfig paperConfig()
{
    RssCppConfig config{};
    config.control_period_s = 0.01F;
    const double positions[8]{
        0.3275, 0.1675,
        -0.3275, 0.1675,
        -0.3275, -0.1675,
        0.3275, -0.1675,
    };
    for (int index = 0; index < 8; ++index) {
        config.wheel_positions_m[index] = positions[index];
    }
    config.q[0] = 30.0F;
    config.q[4] = 30.0F;
    config.q[8] = 1.0F;
    config.r[0] = 0.3F;
    config.r[4] = 0.3F;
    config.r[8] = 0.3F;
    config.max_wheel_speed_mps = 5.0F;
    config.max_wheel_steering_rate_rad_per_s = 15.7079632679F;
    config.proximal_weight = 0.01F;
    return config;
}

int runBridgeTest()
{
    if (rss_cpp_config_size() != sizeof(RssCppConfig) ||
        rss_cpp_result_size() != sizeof(RssCppResult) ||
        rss_cpp_horizon() != RSS_CPP_HORIZON ||
        rss_cpp_wheel_count() != RSS_CPP_WHEEL_COUNT)
        return 1;

    const RssCppConfig config = paperConfig();
    void* handle = rss_cpp_create_with_tracking_mode(&config, 2, "speed_abs", "position", nullptr);
    if (!handle) return 2;

    const double current[3]{0.05, 0.10, 0.0};
    const double body_velocity[3]{0.5, 0.0, 0.0};
    double reference[(RSS_CPP_HORIZON + 1) * 3]{};
    for (int stage = 0; stage <= RSS_CPP_HORIZON; ++stage) {
        reference[3 * stage] = current[0] + 0.0075 * static_cast<double>(stage);
        reference[3 * stage + 1] = current[1];
        reference[3 * stage + 2] = current[2];
    }

    RssCppResult result{};
    const int solve_status = rss_cpp_solve(
        handle, current, reference, body_velocity, &result);
    rss_cpp_destroy(handle);
    if (solve_status != 0 || result.status < 0) return 3;
    if (!(result.total_calculate_time_seconds >= 0.0)) return 8;

    const double cosine = std::cos(current[2]);
    const double sine = std::sin(current[2]);
    bool nonzero_control = false;
    for (int stage = 0; stage < RSS_CPP_HORIZON; ++stage) {
        const double* x = &result.x[6 * stage];
        const double* next = &result.x[6 * (stage + 1)];
        const double* u = &result.u[3 * stage];
        for (int component = 0; component < 3; ++component) {
            if (std::fabs(u[component]) > 1.0e-6) {
                nonzero_control = true;
            }
            if (!nearlyEqual(next[component + 3],
                             x[component + 3] + u[component],
                             1.0e-12)) {
                return 10 + stage;
            }
        }
        const double expected_error[3]{
            x[0] + config.control_period_s *
                (cosine * x[3] - sine * x[4]) +
                reference[3 * stage] - reference[3 * (stage + 1)],
            x[1] + config.control_period_s *
                (sine * x[3] + cosine * x[4]) +
                reference[3 * stage + 1] - reference[3 * (stage + 1) + 1],
            x[2] + config.control_period_s * x[5] +
                reference[3 * stage + 2] - reference[3 * (stage + 1) + 2],
        };
        for (int component = 0; component < 3; ++component) {
            if (!nearlyEqual(next[component], expected_error[component])) {
                return 20 + stage;
            }
        }
    }
    if (RSS_CPP_HORIZON > 1 && !nonzero_control) {
        return 30;
    }

    handle = rss_cpp_create_with_tracking_mode(&config, 2, "speed_abs", "velocity", nullptr);
    if (!handle) return 59;
    double velocity_reference[(RSS_CPP_HORIZON + 1) * 3]{};
    for (int stage = 0; stage <= RSS_CPP_HORIZON; ++stage)
        velocity_reference[3 * stage] = 0.75;
    RssCppResult output{};
    const int status = rss_cpp_solve_velocity(
        handle, current, velocity_reference, body_velocity, &output);
    rss_cpp_destroy(handle);
    if (status != 0 || output.status < 0) return 60;

    // V3 packs the native body velocity in consecutive three-component rows.
    for (int j = 0; j < 3; ++j) {
        if (!nearlyEqual(output.x[j], body_velocity[j])) return 61;
        for (int stage = 0; stage < RSS_CPP_HORIZON; ++stage) {
            const int i = 3 * stage + j;
            if (!nearlyEqual(output.x[i + 3], output.x[i] + output.u[i])) return 62;
        }
    }
    return 0;
}

}  // namespace

int main()
{
    return runBridgeTest();
}
