#ifndef RSS_PLANNER_HPP
#define RSS_PLANNER_HPP

#include <chrono>
#include <stdexcept>
#include <variant>
#include <utility>

#include "rss/detail/hpipm_backend.hpp"

namespace rss {

template<int N>
struct RobotConfig {
    double control_period_s{};

    // Wheel positions [x, y] in the robot body frame, relative to the
    // rotation center. Keep RobotConfig alive and unchanged for the complete
    // Planner lifetime because the Backend retains a non-owning view.
    double wheel_positions_m[N][2]{};

    // World-frame pose-error and body-frame control-increment weights.
    double Q[3][3]{};
    double R[3][3]{};

    double max_wheel_speed_mps{};
    double max_wheel_steering_rate_rad_per_s{};

    double proximal_weight{0.01};
    // Legacy source-compatibility fields; HPIPM mode defaults determine settings.
    double solver_tolerance{};
    int solver_max_iterations{};
    hpipm_mode solver_mode{SPEED_ABS};

    TrackingMode tracking_mode{TrackingMode::Position};
    // Body-frame [vx (m/s), vy (m/s), yaw rate (rad/s)] weights.
    // Identity is a functional default, not a tuned robot-performance choice.
    double Q_v[3][3]{{1., 0., 0.}, {0., 1., 0.}, {0., 0., 1.}};
};

// The only public behavior object. Construct it once and reuse it every MPC
// step. K is the prediction horizon and N is the wheel count.
template<int K, int N>
class Planner {
public:
    static constexpr int kDefaultOuterIterations = 2;
    static constexpr int kMaximumOuterIterations = 3;

    explicit Planner(const RobotConfig<N>& config)
        : backend_(makeBackend(config))
    {
    }

    Planner(const Planner&) = delete;
    Planner& operator=(const Planner&) = delete;
    Planner(Planner&&) = delete;
    Planner& operator=(Planner&&) = delete;

    bool calculate(
        const double (&current_pose_world)[3],
        const double (&reference_pose_world)[K + 1][3],
        const double (&current_body_velocity)[3],
        int outer_iterations = kDefaultOuterIterations)
    {
        if (trackingMode() != TrackingMode::Position)
            throw std::invalid_argument("calculate requires position tracking mode");
        if (outer_iterations < 1 ||
            outer_iterations > kMaximumOuterIterations) {
            throw std::invalid_argument(
                "outer_iterations must be between 1 and 3");
        }
        const auto prepare_start = std::chrono::steady_clock::now();
        withBackend([&](auto& backend) { backend.prepareMpcStep(
            current_pose_world, reference_pose_world, current_body_velocity); });
        const auto prepare_end = std::chrono::steady_clock::now();
        prepare_time_seconds_ = std::chrono::duration<double>(
            prepare_end - prepare_start).count();

        return calculatePrepared(outer_iterations);
    }

    // Reference row k is known body-frame velocity data at t0+k*dt.
    // The task uses rows 1..K against nu_1..nu_K; row 0 is metadata only.
    bool calculateVelocity(
        const double (&current_pose_world)[3],
        const double (&reference_body_velocity)[K + 1][3],
        const double (&current_body_velocity)[3],
        int outer_iterations = kDefaultOuterIterations)
    {
        if (trackingMode() != TrackingMode::Velocity)
            throw std::invalid_argument("calculateVelocity requires velocity tracking mode");
        if (outer_iterations < 1 || outer_iterations > kMaximumOuterIterations)
            throw std::invalid_argument("outer_iterations must be between 1 and 3");
        const auto prepare_start = std::chrono::steady_clock::now();
        withBackend([&](auto& backend) { backend.prepareVelocityMpcStep(
            current_pose_world, reference_body_velocity, current_body_velocity); });
        prepare_time_seconds_ = std::chrono::duration<double>(
            std::chrono::steady_clock::now() - prepare_start).count();
        return calculatePrepared(outer_iterations);
    }

    TrackingMode trackingMode() const noexcept
    { return withBackend([](const auto& backend) { return backend.trackingMode(); }); }
    int nativeStateDimension() const noexcept
    { return withBackend([](const auto& backend) { return backend.nativeStateDimension(); }); }
    std::size_t nativeProblemMemoryBytes() const noexcept
    { return withBackend([](const auto& backend) { return backend.nativeProblemMemoryBytes(); }); }
    std::size_t nativeSolutionMemoryBytes() const noexcept
    { return withBackend([](const auto& backend) { return backend.nativeSolutionMemoryBytes(); }); }
    std::size_t nativeArgumentMemoryBytes() const noexcept
    { return withBackend([](const auto& backend) { return backend.nativeArgumentMemoryBytes(); }); }
    std::size_t nativeWorkspaceMemoryBytes() const noexcept
    { return withBackend([](const auto& backend) { return backend.nativeWorkspaceMemoryBytes(); }); }
    // Facade owns exactly one backend in variant storage sized for the largest.
    std::size_t backendStorageBytes() const noexcept { return sizeof(BackendVariant); }
    const d_ocp_qcqp_dim& nativeDimensions() const noexcept
    { return withBackend([](const auto& backend) -> const d_ocp_qcqp_dim& { return backend.nativeDimensions(); }); }
    const double (*executionRawVelocity() const noexcept)[3]
    { return withBackend([](const auto& backend) { return backend.executionRawVelocity(); }); }
    bool executionRawVelocityAvailable() const noexcept
    { return withBackend([](const auto& backend) { return backend.executionRawVelocityAvailable(); }); }
    bool executionPoseReconstructed() const noexcept
    { return withBackend([](const auto& backend) { return backend.executionPoseReconstructed(); }); }
    double referenceObjectiveConstant() const noexcept
    { return withBackend([](const auto& backend) { return backend.referenceObjectiveConstant(); }); }

    // First predicted body velocity nu_1 = [vx, vy, yaw_rate]. The returned
    // pointer remains valid for this Planner's lifetime and is updated by the
    // next calculate() call.
    const double* velocity() const noexcept
    {
        return &x_[1][3];
    }

    const double (*controlSequence() const noexcept)[3]
    {
        return u_;
    }

    const double (*stateSequence() const noexcept)[6]
    {
        return x_;
    }

    const SolverIterationDiagnostics* diagnostics() const noexcept
    {
        return diagnostics_;
    }

    bool allIterationsSolved() const noexcept
    {
        return all_iterations_solved_;
    }

    const detail::ExecutionSelectionDiagnostics& executionDiagnostics() const noexcept
    {
        return withBackend([](const auto& backend) -> const detail::ExecutionSelectionDiagnostics& { return backend.executionDiagnostics(); });
    }
    const double (*executionAnchor() const noexcept)[3]
    { return withBackend([](const auto& backend) { return backend.executionAnchor(); }); }
    const double (*executionRawState() const noexcept)[6]
    { return withBackend([](const auto& backend) { return backend.executionRawState(); }); }
    const d_ocp_qcqp_ipm_arg& nativeSolverArguments() const noexcept
    {
        return withBackend([](const auto& backend) -> const d_ocp_qcqp_ipm_arg& { return backend.nativeSolverArguments(); });
    }

    static constexpr int maximumOuterIterations() noexcept
    {
        return kMaximumOuterIterations;
    }

    // Time spent updating the per-MPC-step dynamics, initial state, and the
    // zero-control incumbent. It excludes all HPIPM solves and output copies.
    double prepareTimeSeconds() const noexcept
    {
        return prepare_time_seconds_;
    }

private:
    using Backend6 = detail::HpipmBackend<K, N, 6>;
    using Backend3 = detail::HpipmBackend<K, N, 3>;
    using BackendVariant = std::variant<Backend6, Backend3>;
    static BackendVariant makeBackend(const RobotConfig<N>& config)
    {
        if (config.tracking_mode == TrackingMode::Velocity) {
            return BackendVariant(std::in_place_type<Backend3>, config.control_period_s,
                config.wheel_positions_m, config.Q, config.R, config.max_wheel_speed_mps,
                config.max_wheel_steering_rate_rad_per_s, config.proximal_weight,
                config.solver_tolerance, config.solver_max_iterations, config.solver_mode,
                config.tracking_mode, config.Q_v);
        }
        if (config.tracking_mode != TrackingMode::Position)
            throw std::invalid_argument("unknown tracking mode");
        return BackendVariant(std::in_place_type<Backend6>, config.control_period_s,
            config.wheel_positions_m, config.Q, config.R, config.max_wheel_speed_mps,
            config.max_wheel_steering_rate_rad_per_s, config.proximal_weight,
            config.solver_tolerance, config.solver_max_iterations, config.solver_mode,
            config.tracking_mode, config.Q_v);
    }
    template<class Function> decltype(auto) withBackend(Function&& function)
    { return std::visit(std::forward<Function>(function), backend_); }
    template<class Function> decltype(auto) withBackend(Function&& function) const
    { return std::visit(std::forward<Function>(function), backend_); }

    bool calculatePrepared(int outer_iterations)
    {
        resetAnchor();
        resetResult();
        all_iterations_solved_ = true;

        // Algorithm 1 in the RSS paper. Two refinements are the current
        // pipeline default; callers can explicitly request one through three
        // iterations for convergence studies and historical regression.
        for (int iteration = 0; iteration < outer_iterations; ++iteration) {
            const bool accepted = withBackend([&](auto& backend) { return backend.solveConvexSubproblem(
                u_hat_, candidate_u_, candidate_x_, diagnostics_[iteration]); });
            if (accepted) {
                for (int stage = 0; stage < K; ++stage) {
                    for (int component = 0; component < 3; ++component) {
                        u_hat_[stage][component] =
                            candidate_u_[stage][component];
                        u_[stage][component] =
                            candidate_u_[stage][component];
                    }
                }
                for (int stage = 0; stage <= K; ++stage) {
                    for (int component = 0; component < 6; ++component) {
                        x_[stage][component] =
                            candidate_x_[stage][component];
                    }
                }
            } else {
                all_iterations_solved_ = false;
                // A physically checked candidate may still be executable
                // without convergence or current convex-subset feasibility;
                // it cannot update the RSS anchor for another refinement.
                break;
            }
        }
        withBackend([&](auto& backend) { backend.selectExecutionCandidate(u_, x_); });
        return all_iterations_solved_;
    }

    void resetAnchor()
    {
        // Paper static initialization: u^(0) = 0.
        for (int stage = 0; stage < K; ++stage) {
            for (int component = 0; component < 3; ++component) {
                u_hat_[stage][component] = 0.0;
            }
        }
    }

    void resetResult()
    {
        for (int stage = 0; stage < K; ++stage) {
            for (int component = 0; component < 3; ++component) {
                u_[stage][component] = 0.0;
                candidate_u_[stage][component] = 0.0;
            }
        }
        withBackend([&](const auto& backend) { backend.copyZeroControlStateSequence(x_); });
        for (int stage = 0; stage <= K; ++stage) {
            for (int component = 0; component < 6; ++component) {
                candidate_x_[stage][component] = x_[stage][component];
            }
        }
        for (auto& diagnostic : diagnostics_) {
            diagnostic = SolverIterationDiagnostics{};
        }
    }

    BackendVariant backend_;

    // Algorithm 1 outer-loop anchor u_hat and current solution u.
    double u_hat_[K][3]{};
    double u_[K][3]{};
    double x_[K + 1][6]{};
    double candidate_u_[K][3]{};
    double candidate_x_[K + 1][6]{};
    // Keep three slots so the public diagnostics storage and C bridge ABI
    // remain compatible with the historical three-refinement implementation.
    // Unused slots are reset to SolverIterationDiagnostics{} (status == -1).
    SolverIterationDiagnostics diagnostics_[kMaximumOuterIterations]{};
    bool all_iterations_solved_{};
    double prepare_time_seconds_{};
};

}  // namespace rss

#endif  // RSS_PLANNER_HPP
