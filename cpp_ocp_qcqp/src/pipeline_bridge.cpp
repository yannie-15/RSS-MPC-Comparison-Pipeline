#include "rss/pipeline_bridge.h"
#include "rss/position_planner.hpp"
#include "rss/velocity_planner.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <exception>
#include <sstream>
#include <string>
#include <string_view>

namespace {

constexpr int K = RSS_CPP_HORIZON;
constexpr int N = RSS_CPP_WHEEL_COUNT;

thread_local std::string g_last_error;

rss::RobotConfig<N> makeConfig(
    const RssCppConfig& input, const float* velocity_q)
{
    rss::RobotConfig<N> config{};
    config.control_period_s = input.control_period_s;
    float (&positions)[RSS_CPP_WHEEL_COUNT][2] = config.wheel_positions_m;
    for (int wheel = 0; wheel < RSS_CPP_WHEEL_COUNT; ++wheel)
        std::copy_n(input.wheel_positions_m + 2 * wheel, 2, positions[wheel]);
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
    if (velocity_q != nullptr) {
        for (int row = 0; row < 3; ++row)
            for (int column = 0; column < 3; ++column)
                config.Q_v[row][column] = velocity_q[3 * row + column];
    }
    return config;
}

// Only one concrete planner is constructed. Its configuration outlives it.
struct BridgeHandle {
    BridgeHandle(const rss::RobotConfig<N>& input, int rounds, bool velocity)
        : config(input), outer_iterations(rounds), velocity_tracking(velocity) {}
    virtual ~BridgeHandle() = default;

    const rss::RobotConfig<N> config;
    const int outer_iterations;
    const bool velocity_tracking;
};

struct PositionHandle final : BridgeHandle, rss::PositionPlanner<K, N> {
    PositionHandle(const rss::RobotConfig<N>& input, int rounds)
        : BridgeHandle(input, rounds, false), PositionPlanner(config) {}
    using PositionPlanner::backend_;
    using PositionPlanner::u_;
};

struct VelocityHandle final : BridgeHandle, rss::VelocityPlanner<K, N> {
    VelocityHandle(const rss::RobotConfig<N>& input, int rounds)
        : BridgeHandle(input, rounds, true), VelocityPlanner(config) {}
    using VelocityPlanner::backend_;
    using VelocityPlanner::u_;
};

bool finiteValues(const float* values, int count)
{
    return std::all_of(values, values + count, [](float v) { return std::isfinite(v); });
}

}  // namespace

extern "C" {

int32_t rss_cpp_horizon(void) { return RSS_CPP_HORIZON; }
int32_t rss_cpp_wheel_count(void) { return RSS_CPP_WHEEL_COUNT; }
const char* rss_cpp_abi_info_json(void)
{
    thread_local std::string text;
    std::ostringstream out;
    out << "{\"schema_version\":4,\"scalar_type\":\"float32\",\"horizon\":" << RSS_CPP_HORIZON
        << ",\"wheel_count\":" << RSS_CPP_WHEEL_COUNT
        << ",\"config_size\":" << sizeof(RssCppConfig)
        << ",\"result_size\":" << sizeof(RssCppResult)
        << ",\"hpipm_mode\":\"speed_abs\"}";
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

void* rss_cpp_create_f32(
    const RssCppConfig* config, int32_t outer_iterations,
    const char* tracking_name, const float* velocity_q)
{
    g_last_error.clear();
    if (!config || outer_iterations < 1) {
        g_last_error = "a configuration and positive outer iteration count are required";
        return nullptr;
    }
    const std::string_view task(tracking_name == nullptr ? "position" : tracking_name);
    if (task != "position" && task != "velocity") {
        g_last_error = "tracking_mode must be position or velocity";
        return nullptr;
    }
    if (!std::isfinite(config->control_period_s) || config->control_period_s <= 0.f ||
        !std::isfinite(config->max_wheel_speed_mps) ||
        !std::isfinite(config->max_wheel_steering_rate_rad_per_s) ||
        !std::isfinite(config->proximal_weight) ||
        !finiteValues(config->wheel_positions_m, 2 * RSS_CPP_WHEEL_COUNT) ||
        !finiteValues(config->q, 9) || !finiteValues(config->r, 9) ||
        (velocity_q && !finiteValues(velocity_q, 9))) {
        g_last_error = "a positive control period and finite configuration are required";
        return nullptr;
    }
    try {
        const auto input = makeConfig(*config, velocity_q);
        if (task == "velocity")
            return static_cast<BridgeHandle*>(new VelocityHandle(input, outer_iterations));
        return static_cast<BridgeHandle*>(new PositionHandle(input, outer_iterations));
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
    const float* current_pose_world,
    const float* reference_data,
    const float* current_body_velocity,
    RssCppResult* result,
    bool velocity_tracking)
{
    g_last_error.clear();
    if (!handle || !result || !current_pose_world || !reference_data || !current_body_velocity) {
        g_last_error = "solve received a null pointer";
        return -1;
    }
    auto& bridge = *static_cast<BridgeHandle*>(handle);
    if (bridge.velocity_tracking != velocity_tracking) {
        g_last_error = "reference API does not match handle tracking_mode";
        return -1;
    }

    if (!finiteValues(current_pose_world, 3) || !finiteValues(current_body_velocity, 3) ||
        !finiteValues(reference_data, 3 * (RSS_CPP_HORIZON + 1))) {
        g_last_error = "pose, velocity and reference must be finite";
        return -1;
    }
    float current[3], velocity[3], reference[RSS_CPP_HORIZON + 1][3];
    std::copy_n(current_pose_world, 3, current);
    std::copy_n(current_body_velocity, 3, velocity);
    for (int k = 0; k <= RSS_CPP_HORIZON; ++k)
        std::copy_n(reference_data + 3 * k, 3, reference[k]);

    const int nx = velocity_tracking ? 3 : 6;
    const auto run = [&](auto& planner) {
        const auto start = std::chrono::steady_clock::now();
        planner.calculate(current, reference, velocity, bridge.outer_iterations);
        result->total_calculate_time_seconds =
            std::chrono::duration<float>(std::chrono::steady_clock::now() - start).count();

        auto& backend = planner.backend_;
        result->status = backend.workspace_.status;
        result->rounds_completed = bridge.outer_iterations;
        if (!velocity_tracking)
            for (int j = 0; j < 3; ++j)
                result->x[j] = current[j] - reference[0][j];
        std::copy_n(velocity, 3, result->x + nx - 3);

        for (int k = 0; k < RSS_CPP_HORIZON; ++k) {
            std::copy_n(planner.u_[k], 3, result->u + 3 * k);
            float* state = result->x + nx * (k + 1);
            s_ocp_qcqp_sol_get_x(k + 1, &backend.solution_, state);
            for (int j = 0; j < 3; ++j)
                state[nx - 3 + j] += backend.anchor_[k + 1][j];
        }
        return finiteValues(planner.velocity(), 3);
    };
    const bool finite_velocity = velocity_tracking
        ? run(static_cast<VelocityHandle&>(bridge))
        : run(static_cast<PositionHandle&>(bridge));
    if (!finite_velocity || !finiteValues(result->u, RSS_CPP_HORIZON * 3) ||
        !finiteValues(result->x, (RSS_CPP_HORIZON + 1) * nx)) {
        g_last_error = "no finite C++ result";
        return -2;
    }
    return 0;
}

int32_t rss_cpp_solve(void* handle, const float* current_pose_world,
    const float* reference_pose_world, const float* current_body_velocity,
    RssCppResult* result)
{
    return solveBridge(handle, current_pose_world, reference_pose_world,
                       current_body_velocity, result, false);
}

int32_t rss_cpp_solve_velocity(void* handle, const float* current_pose_world,
    const float* reference_body_velocity, const float* current_body_velocity,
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
