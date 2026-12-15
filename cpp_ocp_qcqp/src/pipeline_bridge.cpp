#include "rss/pipeline_bridge.h"

#include "rss/planner.hpp"
#include <hpipm_d_ocp_qp_ipm.h>

#include <cmath>
#include <chrono>
#include <cstddef>
#include <iomanip>
#include <new>
#include <limits>
#include <sstream>
#include <string>

namespace {

thread_local std::string g_last_error;
constexpr char kExecutionPolicyJson[] =
    "\"execution_policy\":\"last_round\",\"execution_checks_performed\":false";

bool finiteArray(const double* values, std::size_t count)
{
    if (values == nullptr) {
        return false;
    }
    for (std::size_t index = 0; index < count; ++index) {
        if (!std::isfinite(values[index])) {
            return false;
        }
    }
    return true;
}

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

bool validateConfig(const RssCppConfig& config)
{
    if (!finiteArray(&config.control_period_s, 1) ||
        !finiteArray(config.wheel_positions_m, RSS_CPP_WHEEL_COUNT * 2) ||
        !finiteArray(config.q, 9) || !finiteArray(config.r, 9) ||
        !finiteArray(&config.max_wheel_speed_mps, 1) ||
        !finiteArray(&config.max_wheel_steering_rate_rad_per_s, 1) ||
        !finiteArray(&config.proximal_weight, 1)) {
        g_last_error = "configuration contains null or non-finite values";
        return false;
    }
    if (config.control_period_s <= 0.0 ||
        config.max_wheel_speed_mps <= 0.0 ||
        config.max_wheel_steering_rate_rad_per_s < 0.0 ||
        config.proximal_weight < 0.0) {
        g_last_error = "configuration contains an invalid limit";
        return false;
    }
    return true;
}

void* createBridge(
    const RssCppConfig* config,
    int32_t outer_iterations,
    enum hpipm_mode mode,
    rss::TrackingMode tracking_mode = rss::TrackingMode::Position,
    const double* velocity_q = nullptr)
{
    g_last_error.clear();
    if (config == nullptr || !validateConfig(*config)) {
        if (config == nullptr) {
            g_last_error = "configuration pointer is null";
        }
        return nullptr;
    }
    if (outer_iterations < 1 ||
        outer_iterations > RSS_CPP_MAX_OUTER_ITERATIONS) {
        g_last_error = "outer_iterations must be between 1 and 3";
        return nullptr;
    }
    if (velocity_q != nullptr && !finiteArray(velocity_q, 9)) {
        g_last_error = "velocity_q contains non-finite values";
        return nullptr;
    }
    const auto native = makeConfig(*config, mode, tracking_mode, velocity_q);
    if (!rss::detail::validTrackingConfig(native)) {
        g_last_error = "velocity objective weights must be finite, symmetric and positive semidefinite";
        return nullptr;
    }
    try {
        return new BridgeHandle(native, outer_iterations);
    } catch (const std::exception& error) {
        g_last_error = error.what();
    } catch (...) {
        g_last_error = "unknown exception while creating Planner";
    }
    return nullptr;
}

}  // namespace

extern "C" {

int32_t rss_cpp_horizon(void) { return RSS_CPP_HORIZON; }
int32_t rss_cpp_wheel_count(void) { return RSS_CPP_WHEEL_COUNT; }
const char* rss_cpp_abi_info_json(void)
{
    thread_local std::string text;
    std::ostringstream out;
    out << "{\"schema_version\":1,\"horizon\":" << RSS_CPP_HORIZON
        << ",\"wheel_count\":" << RSS_CPP_WHEEL_COUNT
        << ",\"config_size\":" << sizeof(RssCppConfig)
        << ",\"result_size\":" << sizeof(RssCppResult)
        << ",\"result_v2_size\":" << sizeof(RssCppResultV2)
        << ",\"result_v2_abi_version\":2,\"default_hpipm_mode\":\"speed_abs\","
        << kExecutionPolicyJson << '}';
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

size_t rss_cpp_result_v2_size(void) { return sizeof(RssCppResultV2); }

void* rss_cpp_create(const RssCppConfig* config)
{
    // Retain the historical three-outer budget; use the formal SPEED_ABS default.
    return createBridge(config, RSS_CPP_MAX_OUTER_ITERATIONS, SPEED_ABS);
}

void* rss_cpp_create_with_outer_iterations(
    const RssCppConfig* config,
    int32_t outer_iterations)
{
    return createBridge(config, outer_iterations, SPEED_ABS);
}

void* rss_cpp_create_with_hpipm_mode(
    const RssCppConfig* config,
    int32_t outer_iterations,
    const char* mode)
{
    g_last_error.clear();
    if (mode == nullptr) {
        return createBridge(config, outer_iterations, SPEED_ABS);
    }
    const std::string name(mode);
    if (name == "default") return createBridge(config, outer_iterations, SPEED_ABS);
    if (name == "robust") return createBridge(config, outer_iterations, ROBUST);
    if (name == "speed_abs") return createBridge(config, outer_iterations, SPEED_ABS);
    if (name == "speed") return createBridge(config, outer_iterations, SPEED);
    if (name == "balance") return createBridge(config, outer_iterations, BALANCE);
    g_last_error = "HPIPM mode must be robust, speed_abs, speed, or balance";
    return nullptr;
}

void* rss_cpp_create_with_tracking_mode(
    const RssCppConfig* config, int32_t outer_iterations,
    const char* hpipm_name, const char* tracking_name, const double* velocity_q)
{
    g_last_error.clear();
    const std::string task(tracking_name == nullptr ? "position" : tracking_name);
    rss::TrackingMode tracking_mode;
    if (task == "position") tracking_mode = rss::TrackingMode::Position;
    else if (task == "velocity") tracking_mode = rss::TrackingMode::Velocity;
    else {
        g_last_error = "tracking_mode must be position or velocity";
        return nullptr;
    }
    const std::string solver(hpipm_name == nullptr ? "default" : hpipm_name);
    enum hpipm_mode mode;
    if (solver == "default" || solver == "speed_abs") mode = SPEED_ABS;
    else if (solver == "robust") mode = ROBUST;
    else if (solver == "speed") mode = SPEED;
    else if (solver == "balance") mode = BALANCE;
    else {
        g_last_error = "HPIPM mode must be robust, speed_abs, speed, or balance";
        return nullptr;
    }
    return createBridge(config, outer_iterations, mode, tracking_mode, velocity_q);
}

void* rss_cpp_create_v2(const RssCppConfig* config, int32_t outer_iterations,
    const char* hpipm_name, const char* tracking_name,
    const char* formulation_name, const double* velocity_q)
{
    g_last_error.clear();
    const std::string task(tracking_name == nullptr ? "position" : tracking_name);
    if (task != "position" && task != "velocity") {
        g_last_error = "tracking_mode must be position or velocity"; return nullptr;
    }
    if (formulation_name != nullptr && std::string(formulation_name) != "reduced3") {
        g_last_error = "velocity_formulation is deprecated; only NULL or reduced3 is accepted; legacy6 velocity is unavailable";
        return nullptr;
    }
    const std::string solver(hpipm_name == nullptr ? "default" : hpipm_name);
    enum hpipm_mode mode;
    if (solver == "default" || solver == "speed_abs") mode = SPEED_ABS;
    else if (solver == "robust") mode = ROBUST;
    else if (solver == "speed") mode = SPEED;
    else if (solver == "balance") mode = BALANCE;
    else { g_last_error = "HPIPM mode must be robust, speed_abs, speed, or balance"; return nullptr; }
    return createBridge(config, outer_iterations, mode,
        task == "velocity" ? rss::TrackingMode::Velocity : rss::TrackingMode::Position,
        velocity_q);
}

const char* rss_cpp_hpipm_settings_json(void* handle)
{
    if (handle == nullptr) {
        g_last_error = "HPIPM settings received a null handle";
        return nullptr;
    }
    const auto& arg = static_cast<BridgeHandle*>(handle)->planner.nativeSolverArguments();
    const char* mode = "unknown";
    switch (arg.mode) {
        case ROBUST: mode = "robust"; break;
        case SPEED_ABS: mode = "speed_abs"; break;
        case SPEED: mode = "speed"; break;
        case BALANCE: mode = "balance"; break;
    }
    thread_local std::string text;
    std::ostringstream out;
    out << std::setprecision(17) << "{\"mode\":\"" << mode << '"';
    const auto number = [&](const char* name, double value) {
        out << ",\"" << name << "\":";
        if (std::isfinite(value)) out << value; else out << "null";
    };
    const auto integer = [&](const char* name, auto value) { out << ",\"" << name << "\":" << value; };
    const auto common = [&](const auto& a) {
#define D(field) number(#field, a.field)
#define I(field) integer(#field, a.field)
        D(mu0); D(alpha_min); D(res_g_max); D(res_b_max); D(res_d_max); D(res_m_max);
        D(dual_gap_max); D(reg_prim); D(lam_min); D(t_min); D(tau_min); D(lam0_min); D(t0_min); D(m_safe);
        I(iter_max); I(stat_max); I(pred_corr); I(cond_pred_corr); I(itref_pred_max); I(itref_corr_max);
        I(warm_start); I(square_root_alg); I(lq_fact); I(abs_form); I(comp_dual_sol_eq); I(comp_res_exit);
        I(comp_res_pred); I(split_step); I(t_lam_min); I(t0_init);
        integer("mode_code", a.mode); I(memsize);
#undef D
#undef I
    };
    common(arg);
    out << ",\"qp_arg\":";
    if (arg.qp_arg == nullptr) {
        out << "null";
    } else {
        // Record nested QP flags independently; do not repair or infer them.
        const auto& qp = *arg.qp_arg;
        out << "{\"dim\":null,\"dim_pointer_is_null\":" << (qp.dim == nullptr ? "true" : "false");
        common(qp);
        integer("mehr_prob", qp.mehr_prob);
        integer("var_init_scheme", qp.var_init_scheme);
        integer("update_fact_exit", qp.update_fact_exit);
        out << '}';
    }
    out << '}';
    text = out.str();
    return text.c_str();
}

void rss_cpp_destroy(void* handle)
{
    delete static_cast<BridgeHandle*>(handle);
}

static int32_t rejectStep(void* handle, const char* message)
{
    if (handle) static_cast<BridgeHandle*>(handle)->planner.invalidateStep();
    g_last_error = message;
    return -1;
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
    if (handle == nullptr || result == nullptr ||
        !finiteArray(current_pose_world, 3) ||
        !finiteArray(reference_data, (RSS_CPP_HORIZON + 1) * 3) ||
        !finiteArray(current_body_velocity, 3)) {
        return rejectStep(handle, "solve received a null pointer or non-finite input");
    }

    double current[3]{};
    double reference[RSS_CPP_HORIZON + 1][3]{};
    double velocity[3]{};
    for (int component = 0; component < 3; ++component) {
        current[component] = current_pose_world[component];
        velocity[component] = current_body_velocity[component];
    }
    for (int stage = 0; stage <= RSS_CPP_HORIZON; ++stage) {
        for (int component = 0; component < 3; ++component) {
            reference[stage][component] = reference_data[3 * stage + component];
        }
    }

    try {
        BridgeHandle& bridge = *static_cast<BridgeHandle*>(handle);
        if ((bridge.config.tracking_mode == rss::TrackingMode::Velocity) != velocity_tracking) {
            return rejectStep(handle, "reference API does not match handle tracking_mode");
        }
        const auto calculate_start = std::chrono::steady_clock::now();
        bridge.planner.calculate(current, reference, velocity, bridge.outer_iterations);
        const auto calculate_end = std::chrono::steady_clock::now();

        const double (*u)[3] = bridge.planner.controlSequence();
        const double (*x)[6] = bridge.planner.stateSequence();
        const rss::SolverIterationDiagnostics* diagnostics =
            bridge.planner.diagnostics();
        for (int stage = 0; stage < RSS_CPP_HORIZON; ++stage) {
            for (int component = 0; component < 3; ++component) {
                result->u[3 * stage + component] = u[stage][component];
            }
        }
        for (int stage = 0; stage <= RSS_CPP_HORIZON; ++stage) {
            for (int component = 0; component < 6; ++component) {
                result->x[6 * stage + component] = x[stage][component];
            }
        }
        for (int iteration = 0;
             iteration < RSS_CPP_MAX_OUTER_ITERATIONS;
             ++iteration) {
            RssCppIterationDiagnostics& output = result->diagnostic[iteration];
            const rss::SolverIterationDiagnostics& source =
                diagnostics[iteration];
            output.status = source.status;
            output.iterations = source.iterations;
            output.max_residual_stationarity =
                source.max_residual_stationarity;
            output.max_residual_equality =
                source.max_residual_equality;
            output.max_residual_inequality =
                source.max_residual_inequality;
            output.max_residual_complementarity =
                source.max_residual_complementarity;
            output.hpipm_objective = source.hpipm_objective;
            output.solve_time_seconds = source.solve_time_seconds;
            output.solution_finite = source.solution_finite ? 1 : 0;
            output.accepted = source.accepted ? 1 : 0;
        }
        result->all_iterations_solved =
            bridge.planner.allIterationsSolved() ? 1 : 0;
        result->total_calculate_time_seconds =
            std::chrono::duration<double>(
                calculate_end - calculate_start).count();
        result->prepare_time_seconds = bridge.planner.prepareTimeSeconds();
        return 0;
    } catch (const std::exception& error) {
        g_last_error = error.what();
    } catch (...) {
        g_last_error = "unknown exception while solving";
    }
    static_cast<BridgeHandle*>(handle)->planner.invalidateStep();
    return -2;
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

int32_t rss_cpp_solve_velocity_v2(void* handle, const double* current_pose_world,
    const double* reference_body_velocity, const double* current_body_velocity,
    RssCppResultV2* result)
{
    if (result == nullptr || result->abi_version != 2 || result->struct_size != sizeof(RssCppResultV2)) {
        return rejectStep(handle, "v2 result requires abi_version=2 and matching struct_size");
    }
    const int32_t status = solveBridge(handle, current_pose_world, reference_body_velocity,
        current_body_velocity, &result->compatibility, true);
    if (status != 0) return status;
    const auto& planner = static_cast<BridgeHandle*>(handle)->planner;
    result->native_state_dimension = planner.nativeStateDimension();
    result->raw_velocity_available = planner.executionRawVelocityAvailable() ? 1 : 0;
    const auto raw = planner.executionRawVelocity();
    const auto x = planner.stateSequence();
    for (int k = 0; k <= RSS_CPP_HORIZON; ++k)
        for (int j = 0; j < 3; ++j) {
            result->solver_raw_nu[3*k+j] = result->raw_velocity_available
                ? raw[k][j] : std::numeric_limits<double>::quiet_NaN();
            result->reconstructed_pose_world[3*k+j] = x[k][j];
        }
    return 0;
}

const char* rss_cpp_dimensions_json(void* handle)
{
    if (handle == nullptr) { g_last_error = "dimensions received a null handle"; return nullptr; }
    const auto& planner = static_cast<BridgeHandle*>(handle)->planner;
    const auto& dim = planner.nativeDimensions();
    std::ostringstream out;
    out << "{\"schema_version\":2,\"source\":\"live_d_ocp_qcqp_dim\",\"native_state_dimension\":"
        << planner.nativeStateDimension() << ",\"compatibility_state_dimension\":6,\"stages\":[";
    for (int k = 0; k <= RSS_CPP_HORIZON; ++k) {
        if (k) out << ',';
        out << "{\"stage\":" << k << ",\"nx\":" << dim.nx[k] << ",\"nu\":" << dim.nu[k]
            << ",\"n\":" << dim.nx[k]+dim.nu[k] << ",\"nbx\":" << dim.nbx[k]
            << ",\"nbu\":" << dim.nbu[k] << ",\"ng\":" << dim.ng[k] << ",\"nq\":" << dim.nq[k] << '}';
    }
    out << "],\"memory_bytes\":{\"dimension\":" << dim.memsize
        << ",\"argument\":" << planner.nativeSolverArguments().memsize
        << ",\"problem\":" << planner.nativeProblemMemoryBytes()
        << ",\"solution\":" << planner.nativeSolutionMemoryBytes()
        << ",\"workspace\":" << planner.nativeWorkspaceMemoryBytes()
        << ",\"backend_storage\":" << planner.backendStorageBytes()
        << "},\"backend_storage_scope\":\"C++ variant storage retains the larger six-state alternative; live HPIPM allocations and dimensions above describe the selected OCP\"}";
    thread_local std::string text; text = out.str(); return text.c_str();
}

const char* rss_cpp_last_error(void)
{
    return g_last_error.c_str();
}

const char* rss_cpp_execution_info_json(void* handle)
{
    thread_local std::string text;
    std::ostringstream out;
    out << std::setprecision(17) << std::boolalpha
        << "{\"schema_version\":3," << kExecutionPolicyJson
        << ",\"checks_passed\":null,\"data_finite\":null"
           ",\"model_feasible\":null,\"actuator_feasible\":null"
           ",\"dynamics_residual\":null,\"wheel_violation\":null"
           ",\"cone_violation\":null,\"max_first_steering_rate\":null";
    if (handle == nullptr) {
        out << ",\"usable\":false,\"kind\":0}";
        text = out.str();
        return text.c_str();
    }
    const auto& planner = static_cast<BridgeHandle*>(handle)->planner;
    const bool reduced = planner.nativeStateDimension() == 3;
    const auto& selected = planner.executionDiagnostics();
    const auto diagnostics = planner.diagnostics();
    const auto* last = selected.outer > 0 ? &diagnostics[selected.outer - 1] : nullptr;
    const double missing = std::numeric_limits<double>::quiet_NaN();
    const auto number = [&](const char* name, double value) {
        out << ",\"" << name << "\":";
        if (std::isfinite(value)) out << value; else out << "null";
    };
    out << ",\"native_state_dimension\":" << planner.nativeStateDimension()
        << ",\"compatibility_state_dimension\":6,\"pose_reconstructed\":" << reduced
        << ",\"raw_velocity_available\":" << planner.executionRawVelocityAvailable()
        << ",\"usable\":" << selected.usable
        << ",\"approximate_used\":" << selected.approximate
        << ",\"kind\":" << selected.kind
        << ",\"status\":" << selected.status
        << ",\"outer\":" << selected.outer
        << ",\"attempt\":" << selected.attempt
        << ",\"anchor_eligible\":" << (last && last->accepted);
    number("true_cost", last ? last->task_cost : missing);
    number("solver_objective", selected.solver_objective);
    out << ",\"solver_residuals\":[";
    for (int j = 0; j < 4; ++j) {
        if (j) out << ',';
        if (std::isfinite(selected.solver_residuals[j])) out << selected.solver_residuals[j];
        else out << "null";
    }
    out << ']';
    const auto append_value = [&](double value) {
        if (std::isfinite(value)) out << value; else out << "null";
    };
    const auto& config = static_cast<BridgeHandle*>(handle)->config;
    const auto anchor = planner.executionAnchor();
    out << ",\"tracking_mode\":\""
        << (config.tracking_mode == rss::TrackingMode::Velocity ? "velocity" : "position")
        << "\",\"state_model\":\"" << (reduced ? "body_velocity3" : "pose_error_velocity6")
        << "\",\"solver_objective_convention\":\"Native HPIPM objective of the translated subproblem. "
           "Reference and proximal constants are omitted. See iterations_objective[].translation_objective_offset.\"";
    number("selected_anchor_regularization", last ? last->proximal_cost : missing);
    number("reference_objective_constant", planner.referenceObjectiveConstant());
    out << ",\"iterations_objective\":[";
    for (int iteration = 0; iteration < RSS_CPP_MAX_OUTER_ITERATIONS; ++iteration) {
        if (iteration) out << ',';
        const auto& diagnostic = diagnostics[iteration];
        out << "{\"outer\":" << iteration + 1 << ",\"status\":" << diagnostic.status;
        number("task_cost", diagnostic.task_cost);
        number("proximal_cost", diagnostic.proximal_cost);
        number("reference_objective_constant", diagnostic.reference_objective_constant);
        number("proximal_objective_constant", diagnostic.proximal_objective_constant);
        number("translation_objective_offset", diagnostic.translation_objective_offset);
        out << '}';
    }
    out << ']';
    out << ",\"anchor\":[";
    for (int k = 0; k < RSS_CPP_HORIZON; ++k) {
        if (k) out << ',';
        out << '[';
        for (int j = 0; j < 3; ++j) { if (j) out << ','; append_value(anchor[k][j]); }
        out << ']';
    }
    out << ']';
    if (!reduced) {
        const auto raw_state = planner.executionRawState();
        out << ",\"raw_x\":[";
        for (int k = 0; k <= RSS_CPP_HORIZON; ++k) {
            if (k) out << ','; out << '[';
            for (int j = 0; j < 6; ++j) { if (j) out << ','; append_value(raw_state[k][j]); }
            out << ']';
        }
        out << ']';
    } else {
        out << ",\"raw_nu\":";
        if (!planner.executionRawVelocityAvailable()) out << "null";
        else {
            const auto raw_nu = planner.executionRawVelocity(); out << '[';
            for (int k = 0; k <= RSS_CPP_HORIZON; ++k) {
                if (k) out << ','; out << '[';
                for (int j = 0; j < 3; ++j) { if (j) out << ','; append_value(raw_nu[k][j]); }
                out << ']';
            }
            out << ']';
        }
    }
    out << '}';
    text = out.str();
    return text.c_str();
}

}  // extern "C"
