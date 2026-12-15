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
    RSS_CPP_DEFAULT_OUTER_ITERATIONS = 2,
    RSS_CPP_MAX_OUTER_ITERATIONS = 3,
    // Historical name retained as the diagnostics-array ABI capacity.
    RSS_CPP_OUTER_ITERATIONS = RSS_CPP_MAX_OUTER_ITERATIONS
};

// All matrices and trajectories use row-major C order at the ABI boundary.
// wheel_positions_m is [wheel][xy], q/r are [row][column].
typedef struct RssCppConfig {
    double control_period_s;
    double wheel_positions_m[RSS_CPP_WHEEL_COUNT * 2];
    double q[3 * 3];
    double r[3 * 3];
    double max_wheel_speed_mps;
    double max_wheel_steering_rate_rad_per_s;
    double proximal_weight;
    double solver_tolerance;       // Legacy ABI slot; ignored by the native solver.
    int32_t solver_max_iterations; // Legacy ABI slot; ignored by the native solver.
} RssCppConfig;

typedef struct RssCppIterationDiagnostics {
    int32_t status;
    int32_t iterations;
    double max_residual_stationarity;
    double max_residual_equality;
    double max_residual_inequality;
    double max_residual_complementarity;
    double hpipm_objective;
    double solve_time_seconds;
    int32_t solution_finite;
    // Finite controls can form the next RSS anchor regardless of HPIPM status.
    int32_t accepted;
} RssCppIterationDiagnostics;

typedef struct RssCppResult {
    // u[stage][component], dimensions K x 3.
    double u[RSS_CPP_HORIZON * 3];
    // x[stage][component], dimensions (K+1) x 6. Position: [world pose_error;
    // body_velocity]. Velocity: [reconstructed world_pose; body_velocity];
    // this compatibility array is not the native three-state solver output.
    double x[(RSS_CPP_HORIZON + 1) * 6];
    // Attempted rounds occupy the first slots. Unused slots have status=-1
    // and accepted=0. The output arrays describe the last round only.
    RssCppIterationDiagnostics diagnostic[RSS_CPP_MAX_OUTER_ITERATIONS];
    // True if HPIPM returned SUCCESS in every requested round.
    int32_t all_iterations_solved;
    // Planner::calculate only: prepare + requested outer solves + C++
    // bookkeeping.
    // Excludes ctypes/FFI, input conversion, output copies, and initialization.
    double total_calculate_time_seconds;
    // Subset of total_calculate_time_seconds used by the per-step model and
    // initial-state update. It excludes HPIPM solve time.
    double prepare_time_seconds;
} RssCppResult;

// Additive v2 result. Array sizes depend on the compiled horizon; callers must
// query rss_cpp_horizon and the size exports before binding either result. The
// velocity uses a three-state native OCP and a derived six-column output.
// Initialize the header
// before solve_velocity_v2; dimensions always describe the actual native OCP.
typedef struct RssCppResultV2 {
    uint32_t abi_version;
    uint32_t struct_size;
    RssCppResult compatibility;
    int32_t native_state_dimension;
    int32_t raw_velocity_available;
    // Last solver nu[K+1][3], filled with NaNs when unavailable.
    double solver_raw_nu[(RSS_CPP_HORIZON + 1) * 3];
    // Derived in the native controller, before its complete timer ends.
    double reconstructed_pose_world[(RSS_CPP_HORIZON + 1) * 3];
} RssCppResultV2;

// Query metadata BEFORE binding result buffers: K6 and K20 layouts differ.
RSS_CPP_API int32_t rss_cpp_horizon(void);
RSS_CPP_API int32_t rss_cpp_wheel_count(void);
RSS_CPP_API const char* rss_cpp_abi_info_json(void);
RSS_CPP_API size_t rss_cpp_config_size(void);
RSS_CPP_API size_t rss_cpp_result_size(void);
RSS_CPP_API size_t rss_cpp_result_v2_size(void);

// A handle owns one persistent Planner<RSS_CPP_HORIZON,4> and its HPIPM workspace.
// It is not thread-safe. Returns NULL on invalid input or allocation error.
// The historical constructor remains fixed at three outer iterations.
RSS_CPP_API void* rss_cpp_create(const RssCppConfig* config);
// Explicit constructor used by the pipeline. outer_iterations must be in
// [1, RSS_CPP_MAX_OUTER_ITERATIONS]. It leaves the compiled-horizon ABI struct sizes unchanged.
RSS_CPP_API void* rss_cpp_create_with_outer_iterations(
    const RssCppConfig* config,
    int32_t outer_iterations);
// Select HPIPM's complete native default profile: robust, speed_abs, speed,
// or balance. Legacy constructors, NULL mode and "default" select SPEED_ABS.
// Explicit "robust" remains available; struct sizes are fixed for the queried compiled horizon.
RSS_CPP_API void* rss_cpp_create_with_hpipm_mode(
    const RssCppConfig* config,
    int32_t outer_iterations,
    const char* mode);
// Task-mode API; constructors without a task remain position tracking.
// tracking_mode is "position" or "velocity" (NULL selects position).
// velocity_q is a row-major 3x3 Q_v (NULL uses diag(1,1,1)). The existing
// config.r remains the body-velocity-increment weight in both task modes.
RSS_CPP_API void* rss_cpp_create_with_tracking_mode(
    const RssCppConfig* config,
    int32_t outer_iterations,
    const char* hpipm_mode,
    const char* tracking_mode,
    const double* velocity_q);
// Versioned constructor. The deprecated velocity_formulation argument accepts
// only NULL or "reduced3"; task alone selects position6 or velocity3.
// "legacy6" is rejected: no six-state velocity controller is available.
// Both formulations use the selected solver mode's native defaults.
RSS_CPP_API void* rss_cpp_create_v2(
    const RssCppConfig* config, int32_t outer_iterations,
    const char* hpipm_mode, const char* tracking_mode,
    const char* velocity_formulation, const double* velocity_q);
RSS_CPP_API void rss_cpp_destroy(void* handle);

// current_pose_world: 3 doubles
// reference_pose_world: row-major [K+1][3]
// current_body_velocity: 3 doubles
// Returns 0 when the ABI call completed. Solver success/failure is reported
// per outer iteration in result; negative values indicate an ABI/input error.
RSS_CPP_API int32_t rss_cpp_solve(
    void* handle,
    const double* current_pose_world,
    const double* reference_pose_world,
    const double* current_body_velocity,
    RssCppResult* result);

// Explicit velocity-reference API, only for a velocity-tracking handle.
// reference_body_velocity is row-major [K+1][3], known body-frame data at
// t0..tK; components have units [m/s,m/s,rad/s]. The objective compares
// predicted nu_1..nu_K with reference rows 1..K. Row 0 records current time.
// In velocity mode result.x is derived [world_pose;body_velocity], NOT pose
// error or a six-state solver result. Raw native nu is available via JSON/v2.
RSS_CPP_API int32_t rss_cpp_solve_velocity(
    void* handle,
    const double* current_pose_world,
    const double* reference_body_velocity,
    const double* current_body_velocity,
    RssCppResult* result);
RSS_CPP_API int32_t rss_cpp_solve_velocity_v2(
    void* handle, const double* current_pose_world,
    const double* reference_body_velocity, const double* current_body_velocity,
    RssCppResultV2* result);
// Native d_ocp_qcqp_dim fields, queried from the live problem, never inferred
// from a requested mode or from the six-column compatibility output.
RSS_CPP_API const char* rss_cpp_dimensions_json(void* handle);

// Thread-local diagnostic text for the most recent bridge error.
RSS_CPP_API const char* rss_cpp_last_error(void);
// Last-round diagnostics. "usable" indicates numerical output only.
// kind=1 denotes SUCCESS, 2 denotes other finite results, 0 means unavailable.
// No execution checks or fallback. Feasibility fields are null.
RSS_CPP_API const char* rss_cpp_execution_info_json(void* handle);
// Actual native argument fields for this handle; no inferred default values.
RSS_CPP_API const char* rss_cpp_hpipm_settings_json(void* handle);

#ifdef __cplusplus
}
#endif

#endif  // RSS_PIPELINE_BRIDGE_H
