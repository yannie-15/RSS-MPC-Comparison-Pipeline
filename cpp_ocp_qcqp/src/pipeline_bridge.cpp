#include "rss/pipeline_bridge.h"

#include "rss/planner.hpp"

#include <algorithm>
#include <chrono>
#include <exception>
#include <sstream>
#include <string>
#include <string_view>

namespace {

thread_local std::string g_last_error;

rss::RobotConfig<RSS_CPP_WHEEL_COUNT> makeConfig(
    const RssCppConfig& input, enum hpipm_mode mode,
    rss::TrackingMode tracking_mode, const double* velocity_q)
{
    rss::RobotConfig<RSS_CPP_WHEEL_COUNT> config{};
    config.control_period_s = input.control_period_s;
    for (int wheel = 0; wheel < RSS_CPP_WHEEL_COUNT; ++wheel) {
        for (int component = 0; component < 2; ++component) {
            config.wheel_positions_m[wheel][component] =
                input.wheel_positions_m[2 * wheel + component];
        }
    }
    for (int row = 0; row < 3; ++row) {
        for (int column = 0; column < 3; ++column) {
            config.Q[row][column] = input.q[3 * row + column];
            config.R[row][column] = input.r[3 * row + column];
        }
    }
    config.max_wheel_speed_mps = input.max_wheel_speed_mps;
    config.max_wheel_steering_rate_rad_per_s =
        input.max_wheel_steering_rate_rad_per_s;
    config.proximal_weight = input.proximal_weight;
    config.solver_mode = mode;
    config.tracking_mode = tracking_mode;
    if (velocity_q != nullptr) {
        for (int row = 0; row < 3; ++row)
            for (int column = 0; column < 3; ++column)
                config.Q_v[row][column] = velocity_q[3 * row + column];
    }
    return config;
}

struct BridgeHandle {
    BridgeHandle(const rss::RobotConfig<RSS_CPP_WHEEL_COUNT>& input, int rounds)
        : config(input), planner(config), outer_iterations(rounds)
    {
    }

    rss::RobotConfig<RSS_CPP_WHEEL_COUNT> config;
    rss::Planner<RSS_CPP_HORIZON, RSS_CPP_WHEEL_COUNT> planner;
    int outer_iterations;
};

}  // namespace

extern "C" {

int32_t rss_cpp_horizon(void) { return RSS_CPP_HORIZON; }
int32_t rss_cpp_wheel_count(void) { return RSS_CPP_WHEEL_COUNT; }
const char* rss_cpp_abi_info_json(void)
{
    thread_local std::string text;
    std::ostringstream out;
    out << "{\"schema_version\":3,\"horizon\":" << RSS_CPP_HORIZON
        << ",\"wheel_count\":" << RSS_CPP_WHEEL_COUNT
        << ",\"config_size\":" << sizeof(RssCppConfig)
        << ",\"result_size\":" << sizeof(RssCppResult)
        << ",\"default_hpipm_mode\":\"speed_abs\"}";
    text = out.str();
    return text.c_str();
}

size_t rss_cpp_config_size(void)
{
    return sizeof(RssCppConfig);
}

size_t rss_cpp_result_size(void)
{
    return sizeof(RssCppResult);
}

void* rss_cpp_create_with_tracking_mode(
    const RssCppConfig* config, int32_t outer_iterations,
    const char* hpipm_name, const char* tracking_name, const double* velocity_q)
{
    g_last_error.clear();
    if (!config) {
        g_last_error = "configuration pointer is null";
        return nullptr;
    }
    const std::string_view task(tracking_name == nullptr ? "position" : tracking_name);
    rss::TrackingMode tracking_mode;
    if (task == "position") tracking_mode = rss::TrackingMode::Position;
    else if (task == "velocity") tracking_mode = rss::TrackingMode::Velocity;
    else {
        g_last_error = "tracking_mode must be position or velocity";
        return nullptr;
    }
    const std::string_view solver(hpipm_name == nullptr ? "default" : hpipm_name);
    enum hpipm_mode mode;
    if (solver == "default" || solver == "speed_abs") mode = SPEED_ABS;
    else if (solver == "robust") mode = ROBUST;
    else if (solver == "speed") mode = SPEED;
    else if (solver == "balance") mode = BALANCE;
    else {
        g_last_error = "HPIPM mode must be robust, speed_abs, speed, or balance";
        return nullptr;
    }
    try {
        return new BridgeHandle(makeConfig(*config, mode, tracking_mode, velocity_q), outer_iterations);
    } catch (const std::exception& error) {
        g_last_error = error.what();
        return nullptr;
    }
}

void rss_cpp_destroy(void* handle)
{
    delete static_cast<BridgeHandle*>(handle);
}

static int32_t solveBridge(
    void* handle,
    const double* current_pose_world,
    const double* reference_data,
    const double* current_body_velocity,
    RssCppResult* result,
    bool velocity_tracking)
{
    g_last_error.clear();
    if (!handle || !result || !current_pose_world || !reference_data || !current_body_velocity) {
        g_last_error = "solve received a null pointer";
        return -1;
    }
    auto& bridge = *static_cast<BridgeHandle*>(handle);
    if ((bridge.config.tracking_mode == rss::TrackingMode::Velocity) != velocity_tracking) {
        g_last_error = "reference API does not match handle tracking_mode";
        return -1;
    }

    double current[3], velocity[3], reference[RSS_CPP_HORIZON + 1][3];
    std::copy_n(current_pose_world, 3, current);
    std::copy_n(current_body_velocity, 3, velocity);
    for (int k = 0; k <= RSS_CPP_HORIZON; ++k)
        std::copy_n(reference_data + 3 * k, 3, reference[k]);

    const auto start = std::chrono::steady_clock::now();
    result->status = bridge.planner.calculate(current, reference, velocity, bridge.outer_iterations);
    result->total_calculate_time_seconds =
        std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();

    const auto u = bridge.planner.controlSequence();
    for (int k = 0; k < RSS_CPP_HORIZON; ++k)
        std::copy_n(u[k], 3, result->u + 3 * k);
    const int nx = velocity_tracking ? 3 : 6;
    for (int k = 0; k <= RSS_CPP_HORIZON; ++k)
        std::copy_n(bridge.planner.state(k), nx, result->x + nx * k);
    return 0;
}

int32_t rss_cpp_solve(void* handle, const double* current_pose_world,
    const double* reference_pose_world, const double* current_body_velocity,
    RssCppResult* result)
{
    return solveBridge(handle, current_pose_world, reference_pose_world,
                       current_body_velocity, result, false);
}

int32_t rss_cpp_solve_velocity(void* handle, const double* current_pose_world,
    const double* reference_body_velocity, const double* current_body_velocity,
    RssCppResult* result)
{
    return solveBridge(handle, current_pose_world, reference_body_velocity,
                       current_body_velocity, result, true);
}

const char* rss_cpp_last_error(void)
{
    return g_last_error.c_str();
}

}  // extern "C"
