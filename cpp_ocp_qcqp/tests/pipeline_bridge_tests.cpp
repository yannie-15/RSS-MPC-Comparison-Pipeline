#include "rss/pipeline_bridge.h"

#include <algorithm>
#include <cmath>
#include <iostream>
#include <limits>

namespace {

// Unit-test budget for accumulated FP32 roundoff in a short recurrence.
// Log the actual residual separately. This comparison is never used for control.
constexpr float kRoundoff = 8 * RSS_CPP_HORIZON * std::numeric_limits<float>::epsilon();
bool nearlyEqual(float actual, float expected, float tolerance = 2.0e-4F)
{
    return std::isfinite(actual) && std::isfinite(expected) &&
           std::fabs(actual - expected) <=
           tolerance * (1.0F + std::fmax(std::fabs(actual), std::fabs(expected)));
}

RssCppConfig paperConfig()
{
    RssCppConfig config{};
    config.control_period_s = 0.01F;
    const float positions[8]{
        0.3275F, 0.1675F,
        -0.3275F, 0.1675F,
        -0.3275F, -0.1675F,
        0.3275F, -0.1675F,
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
    void* handle = rss_cpp_create_f32(&config, 2, "position", nullptr);
    if (!handle) return 2;

    const float current[3]{0.05F, 0.10F, 0.0F};
    const float body_velocity[3]{0.5F, 0.0F, 0.0F};
    float reference[(RSS_CPP_HORIZON + 1) * 3]{};
    for (int stage = 0; stage <= RSS_CPP_HORIZON; ++stage) {
        reference[3 * stage] = current[0] + 0.0075F * static_cast<float>(stage);
        reference[3 * stage + 1] = current[1];
        reference[3 * stage + 2] = current[2];
    }

    RssCppResult result{};
    if (rss_cpp_solve_velocity(handle, current, reference, body_velocity, &result) == 0) {
        rss_cpp_destroy(handle);
        return 4;
    }
    const float invalid_velocity[3]{std::numeric_limits<float>::quiet_NaN(), 0.0F, 0.0F};
    if (rss_cpp_solve(handle, current, reference, invalid_velocity, &result) == 0) {
        rss_cpp_destroy(handle);
        return 5;
    }
    const int solve_status = rss_cpp_solve(
        handle, current, reference, body_velocity, &result);
    rss_cpp_destroy(handle);
    if (solve_status != 0 || result.status < 0 || result.rounds_completed != 2) return 3;
    if (!(result.total_calculate_time_seconds >= 0.0F)) return 8;

    const float cosine = std::cos(current[2]);
    const float sine = std::sin(current[2]);
    bool nonzero_control = false;
    float max_residual = 0.0F;
    for (int stage = 0; stage < RSS_CPP_HORIZON; ++stage) {
        const float* x = &result.x[6 * stage];
        const float* next = &result.x[6 * (stage + 1)];
        const float* u = &result.u[3 * stage];
        for (int component = 0; component < 3; ++component) {
            if (std::fabs(u[component]) > 1.0e-6F) {
                nonzero_control = true;
            }
            const float expected = x[component + 3] + u[component];
            const float residual = std::fabs(next[component + 3] - expected);
            max_residual = std::max(max_residual, residual);
            if (!nearlyEqual(next[component + 3], expected, kRoundoff)) {
                std::cerr << "P6 stage " << stage << " component " << component
                          << " residual " << residual << '\n';
                return 10 + stage;
            }
        }
        const float expected_error[3]{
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
    std::cout << "P6 status " << result.status << " max velocity residual " << max_residual << '\n';
    if (RSS_CPP_HORIZON > 1 && !nonzero_control) {
        return 30;
    }

    handle = rss_cpp_create_f32(&config, 2, "velocity", nullptr);
    if (!handle) return 59;
    float velocity_reference[(RSS_CPP_HORIZON + 1) * 3]{};
    for (int stage = 0; stage <= RSS_CPP_HORIZON; ++stage)
        velocity_reference[3 * stage] = 0.75F;
    RssCppResult output{};
    const int status = rss_cpp_solve_velocity(
        handle, current, velocity_reference, body_velocity, &output);
    rss_cpp_destroy(handle);
    if (status != 0 || output.status < 0 || output.rounds_completed != 2) return 60;

    max_residual = 0.0F;
    // V3 packs the native body velocity in consecutive three-component rows.
    for (int j = 0; j < 3; ++j) {
        if (!nearlyEqual(output.x[j], body_velocity[j])) return 61;
        for (int stage = 0; stage < RSS_CPP_HORIZON; ++stage) {
            const int i = 3 * stage + j;
            const float expected = output.x[i] + output.u[i];
            const float residual = std::fabs(output.x[i + 3] - expected);
            max_residual = std::max(max_residual, residual);
            if (!nearlyEqual(output.x[i + 3], expected, kRoundoff)) {
                std::cerr << "V3 stage " << stage << " component " << j
                          << " residual " << residual << '\n';
                return 62;
            }
        }
    }
    std::cout << "V3 status " << output.status << " max velocity residual " << max_residual << '\n';
    return 0;
}

}  // namespace

int main()
{
    return runBridgeTest();
}
