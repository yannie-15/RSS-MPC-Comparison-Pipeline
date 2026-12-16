#ifndef RSS_PIPELINE_BRIDGE_H
#define RSS_PIPELINE_BRIDGE_H

#include <stddef.h>
#include <stdint.h>

#if defined(_WIN32)
#  if defined(RSS_CPP_BRIDGE_EXPORTS)
#    define RSS_CPP_API __declspec(dllexport)
#  else
#    define RSS_CPP_API __declspec(dllimport)
#  endif
#else
#  define RSS_CPP_API
#endif

#ifdef __cplusplus
extern "C" {
#endif

#ifndef RSS_CPP_PREDICTION_HORIZON
#define RSS_CPP_PREDICTION_HORIZON 20
#endif
#if RSS_CPP_PREDICTION_HORIZON < 1
#error "RSS_CPP_PREDICTION_HORIZON must be positive"
#endif

enum {
    RSS_CPP_HORIZON = RSS_CPP_PREDICTION_HORIZON,
    RSS_CPP_WHEEL_COUNT = 4,
    RSS_CPP_DEFAULT_OUTER_ITERATIONS = 2
};

// ABI 4. SPEED_ABS with 32-bit floating-point data.
// All matrices and trajectories use row-major C order at the ABI boundary.
// wheel_positions_m is [wheel][xy], q/r are [row][column].
typedef struct RssCppConfig {
    float control_period_s;
    float wheel_positions_m[RSS_CPP_WHEEL_COUNT * 2];
    float q[3 * 3];
    float r[3 * 3];
    float max_wheel_speed_mps;
    float max_wheel_steering_rate_rad_per_s;
    float proximal_weight;
} RssCppConfig;

typedef struct RssCppResult {
    float u[RSS_CPP_HORIZON * 3];
    // Packed native rows. P6 uses six entries per stage, V3 uses three.
    float x[(RSS_CPP_HORIZON + 1) * 6];
    int32_t status; // Final HPIPM status.
    float total_calculate_time_seconds;
    int32_t rounds_completed; // Number of attempted HPIPM solves.
} RssCppResult;

RSS_CPP_API int32_t rss_cpp_horizon(void);
RSS_CPP_API int32_t rss_cpp_wheel_count(void);
RSS_CPP_API const char* rss_cpp_abi_info_json(void);
RSS_CPP_API size_t rss_cpp_config_size(void);
RSS_CPP_API size_t rss_cpp_result_size(void);

// One handle owns one planner. The task is "position" or "velocity".
// velocity_q is a row-major 3x3 matrix. NULL selects the identity.
RSS_CPP_API void* rss_cpp_create_f32(
    const RssCppConfig* config, int32_t outer_iterations,
    const char* tracking_mode, const float* velocity_q);
RSS_CPP_API void rss_cpp_destroy(void* handle);

// Each call takes a pose [3], a reference [K+1][3] and a body velocity [3].
// 0 means finite output, -1 invalid input, -2 unavailable numeric output.
// For 0 and -2 read result->status for the raw HPIPM status.
RSS_CPP_API int32_t rss_cpp_solve(
    void* handle, const float* current_pose_world,
    const float* reference_pose_world, const float* current_body_velocity,
    RssCppResult* result);
RSS_CPP_API int32_t rss_cpp_solve_velocity(
    void* handle, const float* current_pose_world,
    const float* reference_body_velocity, const float* current_body_velocity,
    RssCppResult* result);
RSS_CPP_API const char* rss_cpp_last_error(void);

#ifdef __cplusplus
}
#endif

#endif  // RSS_PIPELINE_BRIDGE_H
