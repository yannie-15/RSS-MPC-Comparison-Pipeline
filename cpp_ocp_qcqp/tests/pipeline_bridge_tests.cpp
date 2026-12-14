#include "rss/pipeline_bridge.h"

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>

namespace {

bool nearlyEqual(double actual, double expected, double tolerance = 2.0e-4)
{
    return std::fabs(actual - expected) <=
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
    // Legacy ABI slots are deliberately populated; native mode defaults must
    // ignore them rather than silently changing the selected solver profile.
    config.solver_tolerance = 1.0e-8F;
    config.solver_max_iterations = 1000;
    return config;
}

int validateResult(
    const RssCppResult& result,
    int active_iterations,
    int error_base)
{
    bool stopped = false;
    int attempted = 0;
    for (int iteration = 0;
         iteration < RSS_CPP_MAX_OUTER_ITERATIONS;
         ++iteration) {
        const RssCppIterationDiagnostics& diagnostic =
            result.diagnostic[iteration];
        if (iteration < active_iterations && !stopped) {
            ++attempted;
            if (diagnostic.status < 0 ||
                (diagnostic.accepted && diagnostic.status != 0) ||
                diagnostic.solution_finite != 1 ||
                diagnostic.solve_time_seconds < 0.0) {
                return error_base + 1 + iteration;
            }
            stopped = diagnostic.accepted == 0;
        } else if (diagnostic.status != -1 || diagnostic.accepted != 0 ||
                   diagnostic.solution_finite != 0) {
            return error_base + 4 + iteration;
        }
    }
    if (result.all_iterations_solved != (!stopped && attempted == active_iterations))
        return error_base;
    return 0;
}

bool hasCheckedOptimizedExecution(void* handle)
{
    const char* text = rss_cpp_execution_info_json(handle);
    return text && std::strstr(text, "\"usable\":true") &&
        std::strstr(text, "\"checks_passed\":true") &&
        std::strstr(text, "\"data_finite\":true") &&
        std::strstr(text, "\"model_feasible\":true") &&
        std::strstr(text, "\"actuator_feasible\":true") &&
        (std::strstr(text, "\"kind\":1,") || std::strstr(text, "\"kind\":2,"));
}

int runBridgeTest()
{
    if (rss_cpp_config_size() != sizeof(RssCppConfig) ||
        rss_cpp_result_size() != sizeof(RssCppResult) ||
        rss_cpp_result_v2_size() != sizeof(RssCppResultV2) ||
        rss_cpp_horizon() != RSS_CPP_HORIZON ||
        rss_cpp_wheel_count() != RSS_CPP_WHEEL_COUNT) {
        return 1;
    }

    RssCppConfig config = paperConfig();
    // All default entry forms use the same complete native SPEED_ABS profile.
    // Legacy tolerance/iteration ABI slots in paperConfig must be ignored.
    void* default_handles[]{
        rss_cpp_create(&config),
        rss_cpp_create_with_outer_iterations(&config, 2),
        rss_cpp_create_with_hpipm_mode(&config, 2, nullptr),
        rss_cpp_create_with_hpipm_mode(&config, 2, "default"),
        rss_cpp_create_with_hpipm_mode(&config, 2, "speed_abs")};
    for (void* value : default_handles) {
        if (!value) return 51;
        const char* settings = rss_cpp_hpipm_settings_json(value);
        const bool valid = settings &&
            std::strstr(settings, "\"mode\":\"speed_abs\"") &&
            std::strstr(settings, "\"iter_max\":15") &&
            std::strstr(settings, "\"warm_start\":0");
        rss_cpp_destroy(value);
        if (!valid) return 52;
    }
    void* robust = rss_cpp_create_with_hpipm_mode(&config, 2, "robust");
    if (!robust) return 53;
    const char* robust_settings = rss_cpp_hpipm_settings_json(robust);
    const bool robust_valid = robust_settings &&
        std::strstr(robust_settings, "\"mode\":\"robust\"") &&
        std::strstr(robust_settings, "\"iter_max\":100");
    rss_cpp_destroy(robust);
    if (!robust_valid) return 54;
    void* handle = rss_cpp_create_with_outer_iterations(
        &config, RSS_CPP_DEFAULT_OUTER_ITERATIONS);
    if (handle == nullptr) {
        return 2;
    }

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
    const bool executable = hasCheckedOptimizedExecution(handle);
    rss_cpp_destroy(handle);
    if (solve_status != 0) {
        return 3;
    }
    if (!executable) return 55;
    const int two_iteration_status = validateResult(
        result, RSS_CPP_DEFAULT_OUTER_ITERATIONS, 4);
    if (two_iteration_status != 0) {
        return two_iteration_status;
    }
    if (!(result.total_calculate_time_seconds >= 0.0) ||
        !(result.prepare_time_seconds >= 0.0) ||
        result.prepare_time_seconds > result.total_calculate_time_seconds) {
        return 8;
    }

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
    if (!nonzero_control) {
        return 30;
    }

    // The legacy constructor must remain an explicit three-outer regression
    // entry even though the current pipeline baseline uses two.
    handle = rss_cpp_create(&config);
    if (handle == nullptr) {
        return 31;
    }
    RssCppResult legacy_result{};
    const int legacy_solve_status = rss_cpp_solve(
        handle, current, reference, body_velocity, &legacy_result);
    const bool legacy_executable = hasCheckedOptimizedExecution(handle);
    rss_cpp_destroy(handle);
    if (legacy_solve_status != 0) {
        return 32;
    }
    if (!legacy_executable) return 56;
    const int legacy_result_status = validateResult(
        legacy_result, RSS_CPP_MAX_OUTER_ITERATIONS, 33);
    if (legacy_result_status != 0) {
        return legacy_result_status;
    }

    if (rss_cpp_create_with_outer_iterations(&config, 0) != nullptr ||
        rss_cpp_create_with_outer_iterations(
            &config, RSS_CPP_MAX_OUTER_ITERATIONS + 1) != nullptr) {
        return 40;
    }
    return 0;
}

}  // namespace

int main()
{
    return runBridgeTest();
}
