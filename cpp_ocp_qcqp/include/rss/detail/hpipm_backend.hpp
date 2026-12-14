#ifndef RSS_DETAIL_HPIPM_BACKEND_HPP
#define RSS_DETAIL_HPIPM_BACKEND_HPP

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <stdexcept>

#include "rss/diagnostics.hpp"
#include "rss/detail/solve_profile.hpp"
#include "rss/detail/candidate_checks.hpp"

extern "C" {
#include <hpipm_common.h>
#include <hpipm_d_ocp_qcqp.h>
#include <hpipm_d_ocp_qcqp_dim.h>
#include <hpipm_d_ocp_qcqp_ipm.h>
#include <hpipm_d_ocp_qcqp_sol.h>
}

namespace rss::detail {

struct ExecutionSelectionDiagnostics {
    bool usable{};
    bool approximate{};
    int kind{}; // 0 unavailable, 1 solved, 2 checked approximate, 3 zero increment.
    int status{-1};
    int outer{};
    int attempt{-1};
    CandidateCheckResult checks{};
    double solver_objective{std::numeric_limits<double>::quiet_NaN()};
    double solver_residuals[4]{};
};

template<int K, int N, int NX = 6>
class HpipmBackend {
    static_assert(NX == 3 || NX == 6, "RSS native state dimension must be 3 or 6");
    static constexpr int kMaximumConstraints = 3 * N;
    static constexpr int kVelocityOffset = NX - 3;
    static constexpr int kCompatibilityOffset = 6 - NX;
    static constexpr int kMaximumVariables = NX + 3;
    static constexpr int kMaximumBoundStorage = 2 * (NX + 4 * N);

public:
    HpipmBackend(
        double control_period_s,
        const double (&wheel_positions_m)[N][2],
        const double (&state_cost)[3][3],
        const double (&control_cost)[3][3],
        double max_wheel_speed_mps,
        double max_wheel_steering_rate_rad_per_s,
        double proximal_weight,
        double solver_tolerance,
        int solver_max_iterations,
        hpipm_mode solver_mode = SPEED_ABS,
        TrackingMode tracking_mode = TrackingMode::Position,
        const double (&velocity_cost)[3][3] = kDefaultVelocityCost);
    ~HpipmBackend();

    HpipmBackend(const HpipmBackend&) = delete;
    HpipmBackend& operator=(const HpipmBackend&) = delete;
    HpipmBackend(HpipmBackend&&) = delete;
    HpipmBackend& operator=(HpipmBackend&&) = delete;

    void prepareMpcStep(
        const double (&current_pose_world)[3],
        const double (&reference_pose_world)[K + 1][3],
        const double (&current_body_velocity)[3]);

    void prepareVelocityMpcStep(
        const double (&current_pose_world)[3],
        const double (&reference_body_velocity)[K + 1][3],
        const double (&current_body_velocity)[3]);

    TrackingMode trackingMode() const noexcept { return tracking_mode_; }
    double referenceObjectiveConstant() const noexcept { return reference_objective_constant_; }

    // Read the actual, restored HPIPM objective for audits. Canonical order
    // is [u;x], with n=NX+3 at control stages and n=NX at the terminal stage.
    // H and g exclude objective constants and use 1/2*z'H*z+g'z.
    int copyObjectiveStage(int stage, double (&H)[9][9], double (&g)[9]) const
    {
        if (stage < 0 || stage > K) throw std::out_of_range("objective stage");
        const int n = dimension_.nu[stage] + dimension_.nx[stage];
        for (int i = 0; i < 9; ++i) {
            g[i] = i < n ? problem_.rqz[stage].pa[i] : 0.;
            for (int j = 0; j < 9; ++j)
                H[i][j] = i < n && j < n ?
                    BLASFEO_DMATEL(problem_.RSQrq + stage, std::max(i,j), std::min(i,j)) : 0.;
        }
        return n;
    }

    bool solveConvexSubproblem(
        const double (&anchor)[K][3],
        double (&u)[K][3],
        double (&x)[K + 1][6],
        SolverIterationDiagnostics& diagnostics);

    void selectExecutionCandidate(double (&u)[K][3], double (&x)[K + 1][6]);
    const ExecutionSelectionDiagnostics& executionDiagnostics() const noexcept
    {
        return execution_;
    }
    const double (*executionAnchor() const noexcept)[3] { return execution_anchor_; }
    // For NX=3 this is a compatibility view: pose is derived from raw nu,
    // not a native solver output. Use raw-velocity availability/provenance.
    const double (*executionRawState() const noexcept)[6] { return execution_raw_x_; }
    const double (*executionRawVelocity() const noexcept)[3] { return execution_raw_velocity_; }
    bool executionRawVelocityAvailable() const noexcept { return execution_raw_velocity_available_; }
    bool executionPoseReconstructed() const noexcept { return NX == 3; }
    int nativeStateDimension() const noexcept { return dimension_.nx[0]; }
    const d_ocp_qcqp_dim& nativeDimensions() const noexcept { return dimension_; }
    const d_ocp_qcqp& nativeProblem() const noexcept { return problem_; }
    std::size_t nativeProblemMemoryBytes() const noexcept { return static_cast<std::size_t>(problem_.memsize); }
    std::size_t nativeSolutionMemoryBytes() const noexcept { return static_cast<std::size_t>(solution_.memsize); }
    std::size_t nativeArgumentMemoryBytes() const noexcept { return static_cast<std::size_t>(argument_.memsize); }
    std::size_t nativeWorkspaceMemoryBytes() const noexcept { return static_cast<std::size_t>(workspace_.memsize); }
    const d_ocp_qcqp_ipm_arg& nativeSolverArguments() const noexcept
    {
        return argument_;
    }

    void copyZeroControlStateSequence(double (&x)[K + 1][6]) const
    {
        for (int stage = 0; stage <= K; ++stage) {
            std::copy_n(zero_control_state_[stage], 6, x[stage]);
        }
    }

    const double* velocity() const noexcept
    {
        return velocity_;
    }

private:
    void prepareCommonMpcStep(
        const double (&current_pose_world)[3],
        const double (&reference_pose_world)[K + 1][3],
        const double (&current_body_velocity)[3]);
    double velocityDynamicsResidual(const double (&u)[K][3],
        const double (&raw_velocity)[K + 1][3]) const
    {
        double residual = 0.;
        for (int j = 0; j < 3; ++j) {
            const double initial = std::abs(raw_velocity[0][j] - cycle_body_velocity_[j]);
            if (!std::isfinite(initial)) return std::numeric_limits<double>::quiet_NaN();
            residual = std::max(residual, initial);
        }
        for (int k = 0; k < K; ++k) for (int j = 0; j < 3; ++j) {
            const double local = std::abs(raw_velocity[k+1][j] - raw_velocity[k][j] - u[k][j]);
            if (!std::isfinite(local)) return std::numeric_limits<double>::quiet_NaN();
            residual = std::max(residual, local);
        }
        return residual;
    }
    void writeSteeringConstraintValues(
        const double* anchor_velocity,
        const double* next_anchor_velocity,
        int first_constraint);

    CandidateChecks<K, N> candidate_checks_;
    double checked_u_[K][3]{};
    double checked_raw_x_[K + 1][6]{};
    double checked_anchor_[K][3]{};
    double execution_anchor_[K][3]{};
    double execution_raw_x_[K + 1][6]{};
    double checked_raw_velocity_[K + 1][3]{};
    double execution_raw_velocity_[K + 1][3]{};
    bool execution_raw_velocity_available_{};
    bool checked_candidate_valid_{};
    ExecutionSelectionDiagnostics checked_candidate_{};
    ExecutionSelectionDiagnostics execution_{};
    double control_period_s_{};
    double max_wheel_speed_mps_{};
    double max_wheel_steering_rate_rad_per_s_{};
    double proximal_weight_{};
    TrackingMode tracking_mode_{TrackingMode::Position};
    double velocity_cost_[3][3]{};
    double reference_objective_constant_{};
    const double (*wheel_positions_m_)[2]{};
    double cycle_body_velocity_[3]{};

    // F rows are dimensionless inequalities D*u0 <= sin(rate*dt).
    double first_step_D_[2 * N * 3]{};
    double first_step_upper_[2 * N]{};
    double first_step_mask_[2 * N]{};
    double first_step_wheel_[N][2]{};
    double first_step_speed_squared_[N]{};


    d_ocp_qcqp_dim dimension_{};
    d_ocp_qcqp problem_{};
    d_ocp_qcqp_sol solution_{};
    d_ocp_qcqp_ipm_arg argument_{};
    d_ocp_qcqp_ipm_ws workspace_{};

    std::uint8_t* dimension_memory_{};
    std::uint8_t* problem_memory_{};
    std::uint8_t* solution_memory_{};
    std::uint8_t* argument_memory_{};
    std::uint8_t* workspace_memory_{};

    // Reused per-stage quadratic-constraint values. The largest stage has N
    // wheel-speed constraints and 2*N steering constraints.
    double qq_[NX * kMaximumConstraints]{};
    double rq_[3 * kMaximumConstraints]{};
    double uq_[kMaximumConstraints]{};

    int perf_outer_index_{};
    double velocity_[3]{};
    double zero_control_state_[K + 1][6]{};
};

template<int K, int N, int NX>
HpipmBackend<K, N, NX>::HpipmBackend(
    double control_period_s,
    const double (&wheel_positions_m)[N][2],
    const double (&state_cost)[3][3],
    const double (&control_cost)[3][3],
    double max_wheel_speed_mps,
    double max_wheel_steering_rate_rad_per_s,
    double proximal_weight,
    double /*solver_tolerance*/,
    int /*solver_max_iterations*/,
    hpipm_mode solver_mode,
    TrackingMode tracking_mode,
    const double (&velocity_cost)[3][3])
    : candidate_checks_(control_period_s, wheel_positions_m,
          NX == 3 ? velocity_cost : state_cost,
          control_cost, max_wheel_speed_mps, max_wheel_steering_rate_rad_per_s,
          tracking_mode),
      control_period_s_(control_period_s),
      max_wheel_speed_mps_(max_wheel_speed_mps),
      max_wheel_steering_rate_rad_per_s_(
          max_wheel_steering_rate_rad_per_s),
      proximal_weight_(proximal_weight),
      tracking_mode_(tracking_mode),
      wheel_positions_m_(wheel_positions_m)
{
    if constexpr (NX == 6) {
        if (tracking_mode_ != TrackingMode::Position)
            throw std::invalid_argument("six-state backend supports position tracking only");
    } else {
        if (tracking_mode_ != TrackingMode::Velocity)
            throw std::invalid_argument("three-state backend supports velocity tracking only");
    }
    if constexpr (NX == 3) {
        validateVelocityWeight(velocity_cost);
        validateVelocityWeight(control_cost);
        if (!std::isfinite(proximal_weight_) || proximal_weight_ < 0.)
            throw std::invalid_argument("proximal weight must be finite and nonnegative");
        for (int i = 0; i < 3; ++i) std::copy_n(velocity_cost[i], 3, velocity_cost_[i]);
    }
    // OCP QCQP dimensions.
    dimension_memory_ = new std::uint8_t[
        d_ocp_qcqp_dim_memsize(K)];
    d_ocp_qcqp_dim_create(
        K,
        &dimension_,
        dimension_memory_);

    for (int stage = 0; stage <= K; ++stage) {
        const int control_dimension = stage < K ? 3 : 0;
        const int state_bounds = stage == 0 ? NX : 0;
        int quadratic_constraints = 3 * N;
        if (stage == 0) {
            quadratic_constraints = 2 * N;
        } else if (stage == K) {
            quadratic_constraints = N;
        }

        d_ocp_qcqp_dim_set_nx(stage, NX, &dimension_);
        d_ocp_qcqp_dim_set_nu(
            stage,
            control_dimension,
            &dimension_);
        d_ocp_qcqp_dim_set_nbx(stage, state_bounds, &dimension_);
        d_ocp_qcqp_dim_set_nbu(stage, 0, &dimension_);
        d_ocp_qcqp_dim_set_ng(stage, stage == 0 ? 2 * N : 0, &dimension_);
        d_ocp_qcqp_dim_set_nq(
            stage,
            quadratic_constraints,
            &dimension_);
        d_ocp_qcqp_dim_set_ns(stage, 0, &dimension_);
        // Match the reference Python implementation: x0 is fixed with
        // identical lbx/ubx values, not HPIPM's separate box-equality list.
        // The latter changes the reduction path for QCQPs and is not needed.
        d_ocp_qcqp_dim_set_nbxe(stage, 0, &dimension_);
        d_ocp_qcqp_dim_set_nbue(stage, 0, &dimension_);
        d_ocp_qcqp_dim_set_nge(stage, 0, &dimension_);
        d_ocp_qcqp_dim_set_nqe(stage, 0, &dimension_);
    }

    // OCP QCQP problem.
    problem_memory_ = new std::uint8_t[
        d_ocp_qcqp_memsize(&dimension_)];
    d_ocp_qcqp_create(&dimension_, &problem_, problem_memory_);
    d_ocp_qcqp_set_all_zero(&problem_);

    // Follow the construction order used by the HPIPM OCP-QCQP examples:
    // dynamics, cost, constraints, solution, IPM arguments, workspace.
    // HPIPM consumes column-major matrices.

    // Dynamics: A, B, b. A and b are refreshed for every MPC step.
    double B[NX * 3]{};
    for (int index = 0; index < 3; ++index) {
        B[(index + kVelocityOffset) + NX * index] = 1.0F;
    }
    for (int stage = 0; stage < K; ++stage) {
        d_ocp_qcqp_set_B(stage, B, &problem_);
    }

    // HPIPM uses 1/2*x'Q*x + q'x + 1/2*u'R*u + r'u.
    // Position task: upper-left 2*Q in native nx6; velocity task: 2*Q_v
    // in the native nx3 state. Only stages 1..K carry a task-state penalty.
    double Q[NX * NX]{};
    double R[3 * 3]{};
    for (int row = 0; row < 3; ++row) {
        for (int column = 0; column < 3; ++column) {
            if constexpr (NX == 6)
                Q[row + NX * column] = 2.0F * state_cost[row][column];
            else
                Q[(row + kVelocityOffset) + NX * (column + kVelocityOffset)] = 2.0F * velocity_cost_[row][column];
            R[row + 3 * column] =
                2.0F *
                (control_cost[row][column] +
                 (row == column ? proximal_weight_ : 0.0F));
        }
    }
    for (int stage = 1; stage <= K; ++stage) {
        d_ocp_qcqp_set_Q(stage, Q, &problem_);
    }
    for (int stage = 0; stage < K; ++stage) {
        d_ocp_qcqp_set_R(stage, R, &problem_);
    }

    // Constraints: idxbx, lbx, ubx, ..., Rq, Sq, Qq, rq, qq, uq.
    // The stage-zero lbx and ubx values are refreshed for every MPC step.
    // Map all six stage-zero state bounds to x_0. These component indices
    // are unrelated to either the horizon K or the wheel count N.
    int state_indices[NX]{};
    for (int j = 0; j < NX; ++j) state_indices[j] = j;
    d_ocp_qcqp_set_idxbx(0, state_indices, &problem_);

    // Fixed quadratic-constraint Hessians Rq, Sq and Qq. Their linear terms
    // rq, qq and bounds uq are refreshed for every convex subproblem.
    constexpr std::size_t maximum_constraints =
        3U * static_cast<std::size_t>(N);
    constexpr std::size_t Rq_size = 9U * maximum_constraints;
    constexpr std::size_t Sq_size = 3U * NX * maximum_constraints;
    constexpr std::size_t Qq_size = NX * NX * maximum_constraints;
    constexpr std::size_t hessian_size = Rq_size + Sq_size + Qq_size;
    double* quadratic_hessian_memory = new double[hessian_size]{};
    double* Rq = quadratic_hessian_memory;
    double* Sq = Rq + Rq_size;
    double* Qq = Sq + Sq_size;

    for (int stage = 0; stage <= K; ++stage) {
        std::fill_n(Rq, Rq_size, 0.0F);
        std::fill_n(Sq, Sq_size, 0.0F);
        std::fill_n(Qq, Qq_size, 0.0F);
        int constraint = 0;

        // Wheel-speed constraints exist at state stages 1..K.
        if (stage > 0) {
            for (int wheel = 0; wheel < N; ++wheel) {
                const double x = wheel_positions_m_[wheel][0];
                const double y = wheel_positions_m_[wheel][1];
                const double wheel_quadratic[3][3]{
                    {1.0F, 0.0F, -y},
                    {0.0F, 1.0F, x},
                    {-y, x, x * x + y * y},
                };
                for (int row = 0; row < 3; ++row) {
                    for (int column = 0; column < 3; ++column) {
                        const int state_row = row + kVelocityOffset;
                        const int state_column = column + kVelocityOffset;
                        const std::size_t packed_column =
                            static_cast<std::size_t>(constraint) * NX +
                            static_cast<std::size_t>(state_column);
                        Qq[static_cast<std::size_t>(state_row) +
                           NX * packed_column] =
                            2.0F * wheel_quadratic[row][column];
                    }
                }
                ++constraint;
            }
        }

        // Steering constraints exist at control stages 0..K-1.
        if (stage < K) {
            for (int wheel = 0; wheel < N; ++wheel) {
                const double x = wheel_positions_m_[wheel][0];
                const double y = wheel_positions_m_[wheel][1];
                const double wheel_quadratic[3][3]{
                    {1.0F, 0.0F, -y},
                    {0.0F, 1.0F, x},
                    {-y, x, x * x + y * y},
                };
                for (int side = 0; side < 2; ++side) {
                    for (int row = 0; row < 3; ++row) {
                        for (int column = 0; column < 3; ++column) {
                            const double value =
                                wheel_quadratic[row][column];
                            const int state_row = row + kVelocityOffset;
                            const int state_column = column + kVelocityOffset;
                            const std::size_t r_column =
                                static_cast<std::size_t>(constraint) * 3U +
                                static_cast<std::size_t>(column);
                            const std::size_t s_column =
                                static_cast<std::size_t>(constraint) * NX +
                                static_cast<std::size_t>(state_column);
                            const std::size_t q_column = s_column;

                            Rq[static_cast<std::size_t>(row) +
                               3U * r_column] = value;
                            Sq[static_cast<std::size_t>(row) +
                               3U * s_column] = value;
                            Qq[static_cast<std::size_t>(state_row) +
                               NX * q_column] = 2.0F * value;
                        }
                    }
                    ++constraint;
                }
            }
        }

        if (stage < K) {
            d_ocp_qcqp_set_Rq(stage, Rq, &problem_);
            d_ocp_qcqp_set_Sq(stage, Sq, &problem_);
        }
        d_ocp_qcqp_set_Qq(stage, Qq, &problem_);
    }
    delete[] quadratic_hessian_memory;

    // OCP QCQP solution.
    solution_memory_ = new std::uint8_t[
        d_ocp_qcqp_sol_memsize(&dimension_)];
    d_ocp_qcqp_sol_create(
        &dimension_,
        &solution_,
        solution_memory_);

    // IPM arguments.
    argument_memory_ = new std::uint8_t[
        d_ocp_qcqp_ipm_arg_memsize(&dimension_)];
    d_ocp_qcqp_ipm_arg_create(
        &dimension_,
        &argument_,
        argument_memory_);
    // Keep every solver parameter at the selected HPIPM mode's defaults.
    // Legacy tolerance/iteration arguments are retained for source compatibility.
    d_ocp_qcqp_ipm_arg_set_default(solver_mode, &argument_);

    // IPM workspace.
    workspace_memory_ = new std::uint8_t[
        d_ocp_qcqp_ipm_ws_memsize(&dimension_, &argument_)];
    d_ocp_qcqp_ipm_ws_create(
        &dimension_,
        &argument_,
        &workspace_,
        workspace_memory_);
}

template<int K, int N, int NX>
void HpipmBackend<K, N, NX>::writeSteeringConstraintValues(
    const double* anchor_velocity,
    const double* next_anchor_velocity,
    int first_constraint)
{
    const double steering_step =
        max_wheel_steering_rate_rad_per_s_ * control_period_s_;
    const double steering_sine = std::sin(steering_step);
    const double steering_cosine = std::cos(steering_step);

    for (int wheel = 0; wheel < N; ++wheel) {
        const double x = wheel_positions_m_[wheel][0];
        const double y = wheel_positions_m_[wheel][1];

        // Paper (4): H_n * nu, expanded from
        // H_n = [1, 0, -y_n; 0, 1, x_n].
        const double current_wheel_x =
            anchor_velocity[0] - y * anchor_velocity[2];
        const double current_wheel_y =
            anchor_velocity[1] + x * anchor_velocity[2];
        const double next_wheel_x =
            next_anchor_velocity[0] - y * next_anchor_velocity[2];
        const double next_wheel_y =
            next_anchor_velocity[1] + x * next_anchor_velocity[2];

        // Paper (16), evaluated without storing dense H_n, T or U matrices.
        const double ell_base_x =
            current_wheel_x + steering_sine * next_wheel_x;
        const double ell_base_y =
            current_wheel_y + steering_sine * next_wheel_y;
        const double ell_cross_x = steering_cosine * next_wheel_y;
        const double ell_cross_y = steering_cosine * next_wheel_x;

        const double rotated_base_x =
            next_wheel_x + steering_sine * current_wheel_x;
        const double rotated_base_y =
            next_wheel_y + steering_sine * current_wheel_y;
        const double rotated_cross_x =
            steering_cosine * current_wheel_y;
        const double rotated_cross_y =
            steering_cosine * current_wheel_x;

        const auto write_constraint =
            [&](int constraint,
                double ell_x,
                double ell_y,
                double rotated_ell_x,
                double rotated_ell_y) {
                const double combined_x = ell_x + rotated_ell_x;
                const double combined_y = ell_y + rotated_ell_y;

                qq_[kVelocityOffset + NX * constraint] = -combined_x;
                qq_[kVelocityOffset + 1 + NX * constraint] = -combined_y;
                qq_[kVelocityOffset + 2 + NX * constraint] =
                    y * combined_x - x * combined_y;

                rq_[0 + 3 * constraint] = -rotated_ell_x;
                rq_[1 + 3 * constraint] = -rotated_ell_y;
                rq_[2 + 3 * constraint] =
                    y * rotated_ell_x - x * rotated_ell_y;

                uq_[constraint] = -0.5F *
                    (ell_x * ell_x + ell_y * ell_y);
            };

        write_constraint(
            first_constraint + 2 * wheel,
            ell_base_x - ell_cross_x,
            ell_base_y + ell_cross_y,
            rotated_base_x + rotated_cross_x,
            rotated_base_y - rotated_cross_y);
        write_constraint(
            first_constraint + 2 * wheel + 1,
            ell_base_x + ell_cross_x,
            ell_base_y - ell_cross_y,
            rotated_base_x - rotated_cross_x,
            rotated_base_y + rotated_cross_y);
    }
}

template<int K, int N, int NX>
void HpipmBackend<K, N, NX>::prepareMpcStep(
    const double (&current_pose_world)[3],
    const double (&reference_pose_world)[K + 1][3],
    const double (&current_body_velocity)[3])
{
    if constexpr (NX == 6) {
        prepareCommonMpcStep(current_pose_world, reference_pose_world, current_body_velocity);
    } else {
        throw std::invalid_argument("position reference requires six-state position tracking");
    }
}

template<int K, int N, int NX>
void HpipmBackend<K, N, NX>::prepareCommonMpcStep(
    const double (&current_pose_world)[3],
    const double (&reference_pose_world)[K + 1][3],
    const double (&current_body_velocity)[3])
{
    candidate_checks_.prepareMpcStep(
        current_pose_world, reference_pose_world, current_body_velocity);
    checked_candidate_valid_ = false;
    checked_candidate_ = ExecutionSelectionDiagnostics{};
    execution_ = ExecutionSelectionDiagnostics{};
    execution_raw_velocity_available_ = false;
    for (int k = 0; k < K; ++k)
        std::fill_n(execution_anchor_[k], 3, 0.0);
    perf_outer_index_ = 0;
    rss_perf::reset();
    rss_perf::profile.prepare_calls = 1;
    std::copy_n(
        current_body_velocity,
        3,
        cycle_body_velocity_);


    // F: x0 is fixed by the unchanged initial-state boxes. Therefore the
    // exact first-step two-sided cone is linear in u0 and is implied by
    // the retained RSS conservative quadratic inequalities.
    constexpr int first_step_rows = 2 * N;
    double first_step_C[first_step_rows * NX]{};
    double first_step_lower[first_step_rows]{};
    double first_step_lower_mask[first_step_rows]{};
    const double first_step_angle = max_wheel_steering_rate_rad_per_s_ * control_period_s_;
    const double first_step_st = std::sin(first_step_angle);
    const double first_step_ct = std::cos(first_step_angle);
    std::fill_n(first_step_D_, first_step_rows * 3, 0.0);
    for (int wheel = 0; wheel < N; ++wheel) {
        const double wx = wheel_positions_m_[wheel][0];
        const double wy = wheel_positions_m_[wheel][1];
        const double ax = current_body_velocity[0] - wy * current_body_velocity[2];
        const double ay = current_body_velocity[1] + wx * current_body_velocity[2];
        const double speed = std::hypot(ax, ay);
        const double speed_squared = ax * ax + ay * ay;
        first_step_wheel_[wheel][0] = ax; first_step_wheel_[wheel][1] = ay;
        first_step_speed_squared_[wheel] = speed_squared;
        const bool enabled = std::isfinite(speed) && speed > 1.0e-12 && std::isfinite(speed_squared) && speed_squared > 0.0;
        for (int side = 0; side < 2; ++side) {
            const int row = 2 * wheel + side;
            const double sign = side == 0 ? 1.0 : -1.0;
            first_step_upper_[row] = first_step_st;
            first_step_mask_[row] = enabled ? 1.0 : 0.0;
            if (enabled) {
                // R90(a)=(-ay,ax), coefficient=(-st*a +/- ct*R90(a))/|a|^2.
                const double cx = (-first_step_st * ax - sign * first_step_ct * ay) / speed_squared;
                const double cy = (-first_step_st * ay + sign * first_step_ct * ax) / speed_squared;
                first_step_D_[row + first_step_rows * 0] = cx;
                first_step_D_[row + first_step_rows * 1] = cy;
                first_step_D_[row + first_step_rows * 2] = -wy * cx + wx * cy;
            }
        }
    }
    d_ocp_qcqp_set_C(0, first_step_C, &problem_);
    d_ocp_qcqp_set_D(0, first_step_D_, &problem_);
    d_ocp_qcqp_set_lg(0, first_step_lower, &problem_);
    d_ocp_qcqp_set_ug(0, first_step_upper_, &problem_);
    d_ocp_qcqp_set_lg_mask(0, first_step_lower_mask, &problem_);
    d_ocp_qcqp_set_ug_mask(0, first_step_mask_, &problem_);

    // x_s = [world-frame pose error; body-frame velocity].
    double A[6 * 6]{};
    for (int index = 0; index < 6; ++index) {
        A[index + 6 * index] = 1.0F;
    }

    const double yaw = current_pose_world[2];
    const double cosine = std::cos(yaw);
    const double sine = std::sin(yaw);
    A[0 + 6 * 3] = cosine * control_period_s_;
    A[0 + 6 * 4] = -sine * control_period_s_;
    A[1 + 6 * 3] = sine * control_period_s_;
    A[1 + 6 * 4] = cosine * control_period_s_;
    A[2 + 6 * 5] = control_period_s_;

    double initial_state[6]{};
    for (int component = 0; component < 3; ++component) {
        initial_state[component] =
            current_pose_world[component] -
            reference_pose_world[0][component];
        initial_state[component + 3] =
            current_body_velocity[component];
    }

    // A zero-control sequence is always the Planner's initial incumbent.
    // Keep its lifted state trajectory available so that a failed first
    // convex solve never publishes stale HPIPM solution memory.
    for (int component = 0; component < 6; ++component) {
        zero_control_state_[0][component] = initial_state[component];
    }
    for (int stage = 0; stage < K; ++stage) {
        double* next_state = zero_control_state_[stage + 1];
        const double* state = zero_control_state_[stage];
        for (int row = 0; row < 6; ++row) {
            double value{};
            for (int column = 0; column < 6; ++column) {
                value += A[row + 6 * column] * state[column];
            }
            if (row < 3) {
                value += reference_pose_world[stage][row] -
                         reference_pose_world[stage + 1][row];
            }
            next_state[row] = value;
        }
    }
    velocity_[0] = zero_control_state_[1][3];
    velocity_[1] = zero_control_state_[1][4];
    velocity_[2] = zero_control_state_[1][5];

    // Runtime dynamics: A, B, b. B was set once in the constructor.
    for (int stage = 0; stage < K; ++stage) {
        double bias[6]{};
        for (int component = 0; component < 3; ++component) {
            bias[component] =
                reference_pose_world[stage][component] -
                reference_pose_world[stage + 1][component];
        }
        if constexpr (NX == 6) {
            d_ocp_qcqp_set_A(stage, A, &problem_);
            d_ocp_qcqp_set_b(stage, bias, &problem_);
        } else {
            double native_A[9]{1.,0.,0.,0.,1.,0.,0.,0.,1.};
            double native_bias[3]{};
            d_ocp_qcqp_set_A(stage, native_A, &problem_);
            d_ocp_qcqp_set_b(stage, native_bias, &problem_);
        }
    }
    d_ocp_qcqp_set_lbx(0, initial_state + kCompatibilityOffset, &problem_);
    d_ocp_qcqp_set_ubx(0, initial_state + kCompatibilityOffset, &problem_);
}

template<int K, int N, int NX>
void HpipmBackend<K, N, NX>::prepareVelocityMpcStep(
    const double (&current_pose_world)[3],
    const double (&reference_body_velocity)[K + 1][3],
    const double (&current_body_velocity)[3])
{
    if constexpr (NX != 3) {
        throw std::invalid_argument("velocity reference requires three-state velocity tracking");
    } else {
        for (int j = 0; j < 3; ++j)
            if (!std::isfinite(current_pose_world[j]) || !std::isfinite(current_body_velocity[j]))
                throw std::invalid_argument("velocity tracking physical inputs must be finite");
        for (int k = 0; k <= K; ++k)
            for (double value : reference_body_velocity[k])
                if (!std::isfinite(value))
                    throw std::invalid_argument("body velocity reference must be finite");

        // Keep the original pose rollout solely for derived compatibility output
        // and independent hard checks. HPIPM's state contains only body velocity;
        // no native pose state or position tracking objective is constructed.
        const double internal_pose_origin[K + 1][3]{};
        prepareCommonMpcStep(current_pose_world, internal_pose_origin, current_body_velocity);
        candidate_checks_.setVelocityReference(reference_body_velocity);
        reference_objective_constant_ = 0.;
        for (int stage = 1; stage <= K; ++stage) {
            double gradient[NX]{};
            for (int row = 0; row < 3; ++row) {
                for (int column = 0; column < 3; ++column) {
                    gradient[row + kVelocityOffset] -= 2. * velocity_cost_[row][column] *
                        reference_body_velocity[stage][column];
                    reference_objective_constant_ += reference_body_velocity[stage][row] *
                        velocity_cost_[row][column] * reference_body_velocity[stage][column];
                }
            }
            d_ocp_qcqp_set_q(stage, gradient, &problem_);
        }
    }
}

template<int K, int N, int NX>
bool HpipmBackend<K, N, NX>::solveConvexSubproblem(
    const double (&anchor)[K][3],
    double (&u)[K][3],
    double (&x)[K + 1][6],
    SolverIterationDiagnostics& diagnostics)
{
    // Runtime cost: proximal linear term around the current anchor.
    for (int stage = 0; stage < K; ++stage) {
        double control_gradient[3]{};
        for (int component = 0; component < 3; ++component) {
            control_gradient[component] =
                -2.0F * proximal_weight_ *
                anchor[stage][component];
        }
        d_ocp_qcqp_set_r(stage, control_gradient, &problem_);
    }

    double anchor_velocity[3]{};
    for (int component = 0; component < 3; ++component) {
        anchor_velocity[component] = cycle_body_velocity_[component];
    }

    constexpr std::size_t qq_size =
        NX * static_cast<std::size_t>(kMaximumConstraints);
    constexpr std::size_t rq_size =
        3U * static_cast<std::size_t>(kMaximumConstraints);
    constexpr std::size_t uq_size =
        static_cast<std::size_t>(kMaximumConstraints);
    // Runtime constraints: rq, qq, uq. Their Hessians are fixed.
    for (int stage = 0; stage <= K; ++stage) {
        std::fill_n(qq_, qq_size, 0.0F);
        std::fill_n(rq_, rq_size, 0.0F);
        std::fill_n(uq_, uq_size, 0.0F);
        int constraint = 0;

        if (stage > 0) {
            for (int wheel = 0; wheel < N; ++wheel) {
                uq_[constraint] =
                    max_wheel_speed_mps_ * max_wheel_speed_mps_;
                ++constraint;
            }
        }

        if (stage < K) {
            double next_anchor_velocity[3]{};
            for (int component = 0; component < 3; ++component) {
                next_anchor_velocity[component] =
                    anchor_velocity[component] +
                    anchor[stage][component];
            }

            writeSteeringConstraintValues(
                anchor_velocity,
                next_anchor_velocity,
                constraint);

            std::copy_n(
                next_anchor_velocity,
                3,
                anchor_velocity);
        }

        if (stage < K) {
            d_ocp_qcqp_set_rq(stage, rq_, &problem_);
        }
        d_ocp_qcqp_set_qq(stage, qq_, &problem_);
        d_ocp_qcqp_set_uq(stage, uq_, &problem_);
    }

    // Each convex subproblem starts from a fresh solution and workspace in
    // the existing buffers. HPIPM's create calls clear the backing memory.
    const auto reset_begin = std::chrono::steady_clock::now();
    solution_ = d_ocp_qcqp_sol{};
    workspace_ = d_ocp_qcqp_ipm_ws{};
    d_ocp_qcqp_sol_create(&dimension_, &solution_, solution_memory_);
    d_ocp_qcqp_ipm_ws_create(
        &dimension_, &argument_, &workspace_, workspace_memory_);
    rss_perf::profile.solution_reset_s +=
        rss_perf::seconds(reset_begin, std::chrono::steady_clock::now());
    ++perf_outer_index_;
    ++rss_perf::profile.outer_calls;


    // Z is an affine coordinate change, not a warm-start setter. Native zero
    // initial variables w=0 correspond to the existing zero-hold rollout z=bar.
    double shifts[K + 1][kMaximumVariables]{}, saved_g[K + 1][kMaximumVariables]{};
    double saved_linear[K + 1][kMaximumConstraints][kMaximumVariables]{};
    double saved_d[K + 1][kMaximumBoundStorage]{}, saved_b[K][NX]{};
    double objective_offset = 0.0, translated_dynamics_bias_max = 0.0;
    std::uint64_t coefficients_before = 14695981039346656037ULL, coefficients_after = 14695981039346656037ULL;
    const auto hash_double = [](std::uint64_t& h, double value) {
        unsigned char bytes[sizeof(double)];std::memcpy(bytes,&value,sizeof(double));
        for (unsigned char byte : bytes) {h ^= byte;h *= 1099511628211ULL;}
    };
    const auto symmetric = [](blasfeo_dmat* h,int i,int j) {return BLASFEO_DMATEL(h,std::max(i,j),std::min(i,j));};
    for (int stage=0;stage<=K;++stage) {
        const int nu=dimension_.nu[stage];
        for (int j=0;j<NX;++j) shifts[stage][nu+j]=zero_control_state_[stage][j + kCompatibilityOffset];
    }
    for (int stage=0;stage<=K;++stage) {
        const int n=dimension_.nu[stage]+dimension_.nx[stage], nb=dimension_.nb[stage],ng=dimension_.ng[stage],nq=dimension_.nq[stage];
        if(ng>8||dimension_.ns[stage]!=0)throw std::runtime_error("Z is scoped to RSS ng<=8 and ns=0");
        const int nc=2*(nb+ng+nq+dimension_.ns[stage]);
        for (int j=0;j<n;++j) {saved_g[stage][j]=problem_.rqz[stage].pa[j];hash_double(coefficients_before,saved_g[stage][j]);}
        for (int j=0;j<nc;++j) {saved_d[stage][j]=problem_.d[stage].pa[j];hash_double(coefficients_before,saved_d[stage][j]);}
        for (int j=0;j<n;++j) {
            double Ha=0.0;for (int k=0;k<n;++k) Ha+=symmetric(problem_.RSQrq+stage,j,k)*shifts[stage][k];
            problem_.rqz[stage].pa[j]=saved_g[stage][j]+Ha;
            objective_offset+=shifts[stage][j]*(saved_g[stage][j]+0.5*Ha);
        }
        for (int c=0;c<nq;++c) {
            double offset=0.0;
            for (int j=0;j<n;++j) {
                const double g=BLASFEO_DMATEL(problem_.DCt+stage,j,ng+c);
                saved_linear[stage][c][j]=g;hash_double(coefficients_before,g);
                double Ha=0.0;for (int k=0;k<n;++k) Ha+=symmetric(&problem_.Hq[stage][c],j,k)*shifts[stage][k];
                BLASFEO_DMATEL(problem_.DCt+stage,j,ng+c)=g+Ha;
                offset+=shifts[stage][j]*(g+0.5*Ha);
            }
            problem_.d[stage].pa[nb+ng+c]-=offset;
            problem_.d[stage].pa[2*nb+2*ng+nq+c]+=offset;
        }
        // General linear rows translate by their full affine value at bar.
        // For F, C=0 and u_bar=0 make this offset exactly zero.
        for(int c=0;c<ng;++c){
            double offset=0.0;for(int j=0;j<n;++j)offset+=BLASFEO_DMATEL(problem_.DCt+stage,j,c)*shifts[stage][j];
            problem_.d[stage].pa[nb+c]-=offset;
            problem_.d[stage].pa[2*nb+ng+nq+c]+=offset;
        }
        // Bound indices are in the combined [u;x] vector.
        for (int j=0;j<nb;++j) {
            const double offset=shifts[stage][problem_.idxb[stage][j]];
            problem_.d[stage].pa[j]-=offset;
            problem_.d[stage].pa[nb+ng+nq+j]+=offset;
        }
        if (stage<K) for (int j=0;j<NX;++j) {
            const double original=problem_.b[stage].pa[j];saved_b[stage][j]=original;hash_double(coefficients_before,original);
            double translated=original;
            for (int k=0;k<n;++k) translated+=BLASFEO_DMATEL(problem_.BAbt+stage,k,j)*shifts[stage][k];
            translated-=shifts[stage+1][dimension_.nu[stage+1]+j];
            problem_.b[stage].pa[j]=translated;
            translated_dynamics_bias_max=std::max(translated_dynamics_bias_max,std::abs(translated));
        }
    }
    if(const char* path=std::getenv("RSS_TRANSLATION_COEFFICIENT_TRACE_PATH")){
        std::ofstream trace(path,std::ios::app);trace<<std::setprecision(17);
        for(int stage=0;stage<=K;++stage){
            const int n=dimension_.nu[stage]+dimension_.nx[stage],nb=dimension_.nb[stage],ng=dimension_.ng[stage],nq=dimension_.nq[stage],nc=2*(nb+ng+nq);
            trace<<"{\"outer\":"<<perf_outer_index_<<",\"stage\":"<<stage<<",\"n\":"<<n<<",\"nu\":"<<dimension_.nu[stage]<<",\"nb\":"<<nb<<",\"ng\":"<<ng<<",\"nq\":"<<nq<<",\"objective_constant_offset_all_stages\":"<<objective_offset;
            const auto vector=[&](const char* name,const double* values,int count){trace<<",\""<<name<<"\":[";for(int j=0;j<count;++j){if(j)trace<<',';if(std::isfinite(values[j]))trace<<values[j];else trace<<"null";}trace<<']';};
            vector("shift",shifts[stage],n);vector("g_original",saved_g[stage],n);vector("g_transformed",problem_.rqz[stage].pa,n);vector("d_original",saved_d[stage],nc);vector("d_transformed",problem_.d[stage].pa,nc);
            double H[kMaximumVariables * kMaximumVariables]{};for(int j=0;j<n;++j)for(int k=0;k<n;++k)H[j*n+k]=symmetric(problem_.RSQrq+stage,j,k);vector("H",H,n*n);
            trace<<",\"idxb\":[";for(int j=0;j<nb;++j){if(j)trace<<',';trace<<problem_.idxb[stage][j];}trace<<']';
            trace<<",\"general_rows\":[";for(int c=0;c<ng;++c){if(c)trace<<',';trace<<"{\"row\":"<<c;double linear[kMaximumVariables]{};for(int j=0;j<n;++j)linear[j]=BLASFEO_DMATEL(problem_.DCt+stage,j,c);vector("linear",linear,n);trace<<'}';}trace<<']';
            trace<<",\"quadratic_rows\":[";
            for(int c=0;c<nq;++c){if(c)trace<<',';trace<<"{\"row\":"<<c;double qH[kMaximumVariables * kMaximumVariables]{},qg[kMaximumVariables]{};for(int j=0;j<n;++j){qg[j]=BLASFEO_DMATEL(problem_.DCt+stage,j,ng+c);for(int k=0;k<n;++k)qH[j*n+k]=symmetric(&problem_.Hq[stage][c],j,k);}vector("Hq",qH,n*n);vector("gq_original",saved_linear[stage][c],n);vector("gq_transformed",qg,n);trace<<'}';}trace<<']';
            if(stage<K){vector("b_original",saved_b[stage],NX);vector("b_transformed",problem_.b[stage].pa,NX);vector("next_state_shift",shifts[stage+1]+dimension_.nu[stage+1],NX);double BA[kMaximumVariables * NX]{};for(int j=0;j<n;++j)for(int k=0;k<NX;++k)BA[j*NX+k]=BLASFEO_DMATEL(problem_.BAbt+stage,j,k);vector("BAbt_slope",BA,n*NX);}
            trace<<"}\n";
        }
    }

    const auto solve_begin = std::chrono::steady_clock::now();
    d_ocp_qcqp_ipm_solve(&problem_, &solution_, &argument_, &workspace_);
    const double elapsed = rss_perf::seconds(
        solve_begin, std::chrono::steady_clock::now());
    rss_perf::profile.solve_s += elapsed;
    ++rss_perf::profile.solve_calls;


    // Preserve native w for audit, then publish original physical coordinates.
    double native_w[K + 1][kMaximumVariables]{};
    for (int stage=0;stage<=K;++stage) {
        const int n=dimension_.nu[stage]+dimension_.nx[stage],nb=dimension_.nb[stage],ng=dimension_.ng[stage],nq=dimension_.nq[stage];
        const int nc=2*(nb+ng+nq+dimension_.ns[stage]);
        for (int j=0;j<n;++j) {problem_.rqz[stage].pa[j]=saved_g[stage][j];hash_double(coefficients_after,problem_.rqz[stage].pa[j]);}
        for (int j=0;j<nc;++j) {problem_.d[stage].pa[j]=saved_d[stage][j];hash_double(coefficients_after,problem_.d[stage].pa[j]);}
        for (int c=0;c<nq;++c) for (int j=0;j<n;++j) {
            BLASFEO_DMATEL(problem_.DCt+stage,j,ng+c)=saved_linear[stage][c][j];hash_double(coefficients_after,BLASFEO_DMATEL(problem_.DCt+stage,j,ng+c));
        }
        if(stage<K)for(int j=0;j<NX;++j){problem_.b[stage].pa[j]=saved_b[stage][j];hash_double(coefficients_after,problem_.b[stage].pa[j]);}
        for(int j=0;j<n;++j){native_w[stage][j]=solution_.ux[stage].pa[j];solution_.ux[stage].pa[j]+=shifts[stage][j];}
    }
    if(coefficients_before!=coefficients_after)throw std::runtime_error("Z coefficient restoration mismatch");

    diagnostics = SolverIterationDiagnostics{};
    diagnostics.reference_objective_constant = reference_objective_constant_;
    diagnostics.translation_objective_offset = objective_offset;
    for (int k = 0; k < K; ++k)
        for (int j = 0; j < 3; ++j)
            diagnostics.proximal_objective_constant += proximal_weight_ * anchor[k][j] * anchor[k][j];
    diagnostics.solve_time_seconds = elapsed;
    d_ocp_qcqp_ipm_get_status(&workspace_, &diagnostics.status);
    d_ocp_qcqp_ipm_get_iter(&workspace_, &diagnostics.iterations);
    d_ocp_qcqp_ipm_get_obj(&workspace_, &diagnostics.hpipm_objective);
    d_ocp_qcqp_ipm_get_max_res_stat(
        &workspace_, &diagnostics.max_residual_stationarity);
    d_ocp_qcqp_ipm_get_max_res_eq(
        &workspace_, &diagnostics.max_residual_equality);
    d_ocp_qcqp_ipm_get_max_res_ineq(
        &workspace_, &diagnostics.max_residual_inequality);
    d_ocp_qcqp_ipm_get_max_res_comp(
        &workspace_, &diagnostics.max_residual_complementarity);
    rss_perf::profile.inner_iterations += diagnostics.iterations;
    rss_perf::profile.last_status = diagnostics.status;

    int attempt_index = -1;
    if (rss_perf::attempt_count < 6) {
        attempt_index = rss_perf::attempt_count++;
        auto& record = rss_perf::attempts[attempt_index];
        record.prepare(K, N);
        record.outer = perf_outer_index_;
        record.status = diagnostics.status;
        record.iterations = diagnostics.iterations;
        record.solve_s = elapsed;

        auto& zr=rss_perf::attempts[attempt_index];zr.translation_recorded=true;
        zr.translation_objective_offset=objective_offset;zr.translated_dynamics_bias_max=translated_dynamics_bias_max;
        zr.translation_before=coefficients_before;zr.translation_after=coefficients_after;
        for(int stage=0;stage<=K;++stage){const int n=dimension_.nu[stage]+dimension_.nx[stage];zr.translation_n[stage]=n;for(int j=0;j<n;++j){zr.translation_shift[stage][j]=shifts[stage][j];zr.translation_native_w[stage][j]=native_w[stage][j];}}

        auto& f_record = rss_perf::attempts[attempt_index];
        f_record.first_step_recorded = true;
        f_record.first_step_ng = 2 * N;
        for (int row = 0; row < 2 * N; ++row) {
            f_record.first_step_upper[row] = first_step_upper_[row];
            f_record.first_step_mask[row] = first_step_mask_[row];
            for (int col = 0; col < 3; ++col) f_record.first_step_D[row][col] = first_step_D_[row + 2 * N * col];
        }
        for (int wheel = 0; wheel < N; ++wheel) {
            f_record.first_step_wheel[wheel][0] = first_step_wheel_[wheel][0];
            f_record.first_step_wheel[wheel][1] = first_step_wheel_[wheel][1];
            f_record.first_step_speed_squared[wheel] = first_step_speed_squared_[wheel];
        }
    }

    bool finite = true;
    for (int stage = 0; stage < K; ++stage) {
        d_ocp_qcqp_sol_get_u(stage, &solution_, u[stage]);
        for (double value : u[stage]) finite = finite && std::isfinite(value);
    }
    double raw_velocity[K + 1][3]{};
    for (int stage = 0; stage <= K; ++stage) {
        if constexpr (NX == 6) {
            d_ocp_qcqp_sol_get_x(stage, &solution_, x[stage]);
            for (double value : x[stage]) finite = finite && std::isfinite(value);
            std::copy_n(x[stage] + 3, 3, raw_velocity[stage]);
        } else {
            d_ocp_qcqp_sol_get_x(stage, &solution_, raw_velocity[stage]);
            for (double value : raw_velocity[stage]) finite = finite && std::isfinite(value);
        }
    }
    const bool raw_finite = finite;
    if constexpr (NX == 3) {
        candidate_checks_.composeVelocityState(raw_velocity, x);
        for (const auto& state : x)
            for (double value : state) finite = finite && std::isfinite(value);
    }
    // Copy actual K/N arrays before rejection; position and reduced velocity
    // remain distinct native solver state representations.
    if (attempt_index >= 0) {
        auto& record = rss_perf::attempts[attempt_index];
        for (int stage = 0; stage < K; ++stage) {
            std::copy_n(u[stage], 3, record.raw_u[stage].data());
            std::copy_n(anchor[stage], 3, record.raw_anchor[stage].data());
        }
        for (int stage = 0; stage <= K; ++stage) {
            if constexpr (NX == 6)
                std::copy_n(x[stage], 6, record.raw_x[stage].data());
            else
                std::copy_n(raw_velocity[stage], 3, record.raw_velocity[stage].data());
        }
        record.raw_recorded = NX == 6;
        record.raw_velocity_recorded = NX == 3;
        record.pose_reconstructed = NX == 3;
        record.solver_state_dimension = NX;
        record.raw_finite = raw_finite;
    }
    diagnostics.solution_finite = finite;
    if (!finite) return false;

    // Objective values and KKT quality diagnostics are recorded above; the
    // independent model and actuator checks decide execution eligibility.
    double rebuilt[K + 1][6]{};
    const auto check = candidate_checks_.evaluate(u, x, anchor, rebuilt,
        NX == 3 ? velocityDynamicsResidual(u, raw_velocity) : 0.);
    diagnostics.task_cost = check.true_cost;
    diagnostics.proximal_cost = 0.;
    for (int k = 0; k < K; ++k) {
        for (int j = 0; j < 3; ++j) {
            const double difference = u[k][j] - anchor[k][j];
            diagnostics.proximal_cost += proximal_weight_ * difference * difference;
        }
    }
    diagnostics.accepted = diagnostics.status == SUCCESS && check.anchor_feasible;
    if (attempt_index >= 0) {
        auto& attempt = rss_perf::attempts[attempt_index];
        attempt.accepted = diagnostics.accepted ? 1 : 0;
        attempt.approximate_usable =
            diagnostics.status != SUCCESS && check.passed ? 1 : 0;
    }
    if (!check.passed) return false;

    // The last independently executable solver candidate is used directly,
    // including nonconverged candidates; no objective-improvement gate applies.
    std::copy_n(&u[0][0], 3 * K, &checked_u_[0][0]);
    std::copy_n(&x[0][0], 6 * (K + 1), &checked_raw_x_[0][0]);
    std::copy_n(&anchor[0][0], 3 * K, &checked_anchor_[0][0]);
    checked_candidate_ = ExecutionSelectionDiagnostics{};
    checked_candidate_.usable = true;
    checked_candidate_.approximate = diagnostics.status != SUCCESS;
    checked_candidate_.kind = checked_candidate_.approximate ? 2 : 1;
    checked_candidate_.status = diagnostics.status;
    checked_candidate_.outer = perf_outer_index_;
    checked_candidate_.attempt = attempt_index;
    checked_candidate_.checks = check;
    checked_candidate_.solver_objective = diagnostics.hpipm_objective;
    checked_candidate_.solver_residuals[0] = diagnostics.max_residual_stationarity;
    checked_candidate_.solver_residuals[1] = diagnostics.max_residual_equality;
    checked_candidate_.solver_residuals[2] = diagnostics.max_residual_inequality;
    checked_candidate_.solver_residuals[3] = diagnostics.max_residual_complementarity;
    std::copy_n(&raw_velocity[0][0], 3 * (K + 1), &checked_raw_velocity_[0][0]);
    checked_candidate_valid_ = true;
    for (int component = 0; component < 3; ++component)
        velocity_[component] = rebuilt[1][component + 3];

    // Execution does not require the conservative RSS proxy check. Only a
    // converged solution inside the current convex subset updates the anchor.
    return diagnostics.accepted;
}

template<int K, int N, int NX>
void HpipmBackend<K, N, NX>::selectExecutionCandidate(
    double (&u)[K][3], double (&x)[K + 1][6])
{
    double rebuilt[K + 1][6]{};
    execution_raw_velocity_available_ = false;
    if (checked_candidate_valid_) {
        const auto check = candidate_checks_.evaluate(
            checked_u_, checked_raw_x_, checked_anchor_, rebuilt,
            NX == 3 ? velocityDynamicsResidual(checked_u_, checked_raw_velocity_) : 0.);
        if (check.passed) {
            std::copy_n(&checked_u_[0][0], 3 * K, &u[0][0]);
            std::copy_n(&rebuilt[0][0], 6 * (K + 1), &x[0][0]);
            std::copy_n(&checked_anchor_[0][0], 3 * K, &execution_anchor_[0][0]);
            std::copy_n(&checked_raw_x_[0][0], 6 * (K + 1), &execution_raw_x_[0][0]);
            std::copy_n(&checked_raw_velocity_[0][0], 3 * (K + 1), &execution_raw_velocity_[0][0]);
            execution_raw_velocity_available_ = true;
            execution_ = checked_candidate_;
            execution_.checks = check;
            for (int component = 0; component < 3; ++component)
                velocity_[component] = x[1][component + 3];
            return;
        }
    }

    // A hold-velocity sequence is a fallback candidate, subject to all the
    // same hard checks from the current state before it can be executed.
    double zero_anchor[K][3]{};
    for (int stage = 0; stage < K; ++stage) std::fill_n(u[stage], 3, 0.0);
    copyZeroControlStateSequence(x);
    execution_ = ExecutionSelectionDiagnostics{};
    execution_.checks = candidate_checks_.evaluate(u, x, zero_anchor, rebuilt);
    execution_.usable = execution_.checks.passed;
    execution_.kind = execution_.usable ? 3 : 0;
    std::copy_n(&zero_anchor[0][0], 3 * K, &execution_anchor_[0][0]);
    std::copy_n(&x[0][0], 6 * (K + 1), &execution_raw_x_[0][0]);
    for (int component = 0; component < 3; ++component)
        velocity_[component] = x[1][component + 3];
}

template<int K, int N, int NX>
HpipmBackend<K, N, NX>::~HpipmBackend()
{
    delete[] workspace_memory_;
    delete[] argument_memory_;
    delete[] solution_memory_;
    delete[] problem_memory_;
    delete[] dimension_memory_;
}

}  // namespace rss::detail

#endif  // RSS_DETAIL_HPIPM_BACKEND_HPP
