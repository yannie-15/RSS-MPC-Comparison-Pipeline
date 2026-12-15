#include "rss/pipeline_bridge.h"

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <limits>
#include <string>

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
    bool all_succeeded = true;
    for (int iteration = 0;
         iteration < RSS_CPP_MAX_OUTER_ITERATIONS;
         ++iteration) {
        const RssCppIterationDiagnostics& diagnostic =
            result.diagnostic[iteration];
        if (iteration < active_iterations) {
            if (diagnostic.status < 0 ||
                diagnostic.accepted != 1 ||
                diagnostic.solution_finite != 1 ||
                diagnostic.solve_time_seconds < 0.0) {
                return error_base + 1 + iteration;
            }
            all_succeeded = all_succeeded && diagnostic.status == 0;
        } else if (diagnostic.status != -1 || diagnostic.accepted != 0 ||
                   diagnostic.solution_finite != 0) {
            return error_base + 4 + iteration;
        }
    }
    if (result.all_iterations_solved != all_succeeded)
        return error_base;
    return 0;
}

bool hasLastRoundPolicy(const char* text)
{
    return text && std::strstr(text, "\"execution_policy\":\"last_round\"") &&
        std::strstr(text, "\"execution_checks_performed\":false");
}

bool hasLastRoundOutput(void* handle, const RssCppResult& result, int rounds)
{
    const char* text = rss_cpp_execution_info_json(handle);
    const int status = result.diagnostic[rounds - 1].status;
    const auto last = "\"status\":" + std::to_string(status) +
        ",\"outer\":" + std::to_string(rounds) +
        ",\"attempt\":" + std::to_string(rounds - 1);
    return hasLastRoundPolicy(text) && std::strstr(text, "\"usable\":true") &&
        std::strstr(text, "\"checks_passed\":null") &&
        std::strstr(text, "\"model_feasible\":null") &&
        std::strstr(text, "\"actuator_feasible\":null") &&
        std::strstr(text, last.c_str()) &&
        std::strstr(text, status == 0 ? "\"kind\":1," : "\"kind\":2,") &&
        std::strstr(text, status == 0 ? "\"approximate_used\":false" : "\"approximate_used\":true");
}

int runBridgeTest()
{
    if (rss_cpp_config_size() != sizeof(RssCppConfig) ||
        rss_cpp_result_size() != sizeof(RssCppResult) ||
        rss_cpp_result_v2_size() != sizeof(RssCppResultV2) ||
        rss_cpp_horizon() != RSS_CPP_HORIZON ||
        rss_cpp_wheel_count() != RSS_CPP_WHEEL_COUNT ||
        !hasLastRoundPolicy(rss_cpp_abi_info_json())) {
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
    const bool has_output = hasLastRoundOutput(handle, result, RSS_CPP_DEFAULT_OUTER_ITERATIONS);
    RssCppResult rejected{};
    const double invalid_velocity[3]{std::numeric_limits<double>::quiet_NaN(), 0., 0.};
    const bool rejected_input =
        rss_cpp_solve(handle, current, reference, invalid_velocity, &rejected) < 0 &&
        std::strstr(rss_cpp_execution_info_json(handle), "\"usable\":false");
    const bool recovered = rss_cpp_solve(handle, current, reference, body_velocity, &rejected) == 0 &&
                           hasLastRoundOutput(handle, rejected, RSS_CPP_DEFAULT_OUTER_ITERATIONS);
    const bool rejected_mode =
        rss_cpp_solve_velocity(handle, current, reference, body_velocity, &rejected) < 0 &&
        std::strstr(rss_cpp_execution_info_json(handle), "\"usable\":false");
    rss_cpp_destroy(handle);
    if (!rejected_input || !recovered || !rejected_mode) return 57;
    if (solve_status != 0) {
        return 3;
    }
    if (!has_output) return 55;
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
    const bool legacy_output = hasLastRoundOutput(handle, legacy_result, RSS_CPP_MAX_OUTER_ITERATIONS);
    rss_cpp_destroy(handle);
    if (legacy_solve_status != 0) {
        return 32;
    }
    if (!legacy_output) return 56;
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
    const double invalid_Qv[9]{1., 2., 0., 2., 1., 0., 0., 0., 1.};
    if (rss_cpp_create_with_tracking_mode(&config, 2, "speed_abs", "velocity", invalid_Qv) != nullptr ||
        !std::strlen(rss_cpp_last_error())) return 58;

    // Stress the iteration budget without overriding the native SPEED_ABS defaults.
    // Even after a finite non-SUCCESS first round, round two must run.
    handle = rss_cpp_create_with_tracking_mode(&config, 2, "speed_abs", "velocity", nullptr);
    if (!handle) return 59;
    double velocity_reference[(RSS_CPP_HORIZON + 1) * 3]{};
    for (int stage = 0; stage <= RSS_CPP_HORIZON; ++stage)
        velocity_reference[3 * stage] = 1000.;
    RssCppResultV2 velocity_result{};
    velocity_result.abi_version = 2;
    velocity_result.struct_size = sizeof(velocity_result);
    const auto& output = velocity_result.compatibility;
    const bool last_round = rss_cpp_solve_velocity_v2(
        handle, current, velocity_reference, body_velocity, &velocity_result) == 0 &&
        velocity_result.native_state_dimension == 3 && velocity_result.raw_velocity_available &&
        hasLastRoundOutput(handle, output, 2);
    rss_cpp_destroy(handle);
    if (!last_round) return 60;
    for (int stage = 0; stage <= RSS_CPP_HORIZON; ++stage)
        for (int j = 0; j < 3; ++j)
            if (velocity_result.solver_raw_nu[3 * stage + j] != output.x[6 * stage + 3 + j])
                return 61;
    return validateResult(output, 2, 62);
}

}  // namespace

int main()
{
    return runBridgeTest();
}
