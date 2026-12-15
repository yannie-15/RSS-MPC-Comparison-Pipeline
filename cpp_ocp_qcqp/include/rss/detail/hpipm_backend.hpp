#ifndef RSS_DETAIL_HPIPM_BACKEND_HPP
#define RSS_DETAIL_HPIPM_BACKEND_HPP

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>

extern "C" {
#include <hpipm_common.h>
#include <hpipm_d_ocp_qcqp.h>
#include <hpipm_d_ocp_qcqp_dim.h>
#include <hpipm_d_ocp_qcqp_ipm.h>
#include <hpipm_d_ocp_qcqp_sol.h>
}

namespace rss {
namespace detail {

template<int K, int N, int NX>
class HpipmBackend {
    static_assert(NX == 3 || NX == 6);
    static constexpr int kMaximumConstraints = 3 * N;
    static constexpr int kVelocityOffset = NX - 3;

public:
    HpipmBackend(
        double control_period_s,
        const double (&wheel_positions_m)[N][2],
        const double (&state_cost)[3][3],
        const double (&control_cost)[3][3],
        double max_wheel_speed_mps,
        double max_wheel_steering_rate_rad_per_s,
        double proximal_weight,
        hpipm_mode solver_mode = SPEED_ABS);
    ~HpipmBackend();

    HpipmBackend(const HpipmBackend&) = delete;
    HpipmBackend& operator=(const HpipmBackend&) = delete;
    HpipmBackend(HpipmBackend&&) = delete;
    HpipmBackend& operator=(HpipmBackend&&) = delete;

    void prepareMpcStep(
        const double (&current_pose_world)[3],
        const double (&reference)[K + 1][3],
        const double (&current_body_velocity)[3]);

    int solveConvexSubproblem(const double (&anchor)[K][3], double (&u)[K][3]);

    const double* state(int stage) const noexcept { return x_[stage]; }

private:
    void writeSteeringConstraintValues(
        const double* anchor_velocity,
        const double* next_anchor_velocity,
        int first_constraint);

    double control_period_s_{};
    double max_wheel_speed_mps_{};
    double max_wheel_steering_rate_rad_per_s_{};
    double proximal_weight_{};
    const double (*state_cost_)[3];
    const double (*wheel_positions_m_)[2]{};
    double cycle_body_velocity_[3]{};
    double x_[K + 1][NX]{};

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
    hpipm_mode solver_mode)
    : control_period_s_(control_period_s),
      max_wheel_speed_mps_(max_wheel_speed_mps),
      max_wheel_steering_rate_rad_per_s_(
          max_wheel_steering_rate_rad_per_s),
      proximal_weight_(proximal_weight),
      state_cost_(state_cost),
      wheel_positions_m_(wheel_positions_m)
{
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
        // Equal lower and upper bounds fix the initial state.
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

    // B is fixed. Only P6 needs to refresh A and b each MPC step.
    double B[NX * 3]{};
    for (int index = 0; index < 3; ++index) {
        B[(index + kVelocityOffset) + NX * index] = 1.0F;
    }
    for (int stage = 0; stage < K; ++stage) {
        d_ocp_qcqp_set_B(stage, B, &problem_);
        if constexpr (NX == 3) {
            // V3 has fixed dynamics: nu[k+1] = nu[k] + u[k].
            double identity[9]{1.,0.,0.,0.,1.,0.,0.,0.,1.};
            double zero[3]{};
            d_ocp_qcqp_set_A(stage, identity, &problem_);
            d_ocp_qcqp_set_b(stage, zero, &problem_);
        }
    }

    // HPIPM uses 1/2*x'Q*x + q'x + 1/2*u'R*u + r'u.
    // Position task: upper-left 2*Q in native nx6; velocity task: 2*Q_v
    // in the native nx3 state. Only stages 1..K carry a task-state penalty.
    double Q[NX * NX]{};
    double R[3 * 3]{};
    for (int row = 0; row < 3; ++row) {
        for (int column = 0; column < 3; ++column) {
            // First three state components are pose error in P6 and body velocity in V3.
            Q[row + NX * column] = 2.0F * state_cost[row][column];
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
    // Map all NX stage-zero state bounds to x_0. These component indices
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
    const double (&reference)[K + 1][3],
    const double (&current_body_velocity)[3])
{
    std::copy_n(current_body_velocity, 3, cycle_body_velocity_);

    // With x0 fixed, the first steering cone is linear in u0.
    constexpr int first_step_rows = 2 * N;
    double first_step_C[first_step_rows * NX]{};
    double first_step_D[first_step_rows * 3]{};
    double first_step_upper[first_step_rows]{};
    double first_step_mask[first_step_rows]{};
    double first_step_lower[first_step_rows]{};
    double first_step_lower_mask[first_step_rows]{};
    const double first_step_angle = max_wheel_steering_rate_rad_per_s_ * control_period_s_;
    const double first_step_st = std::sin(first_step_angle);
    const double first_step_ct = std::cos(first_step_angle);
    for (int wheel = 0; wheel < N; ++wheel) {
        const double wx = wheel_positions_m_[wheel][0];
        const double wy = wheel_positions_m_[wheel][1];
        const double ax = current_body_velocity[0] - wy * current_body_velocity[2];
        const double ay = current_body_velocity[1] + wx * current_body_velocity[2];
        const double speed_squared = ax * ax + ay * ay;
        const bool enabled = std::hypot(ax, ay) > 1.0e-12;
        for (int side = 0; side < 2; ++side) {
            const int row = 2 * wheel + side;
            const double sign = side == 0 ? 1.0 : -1.0;
            first_step_upper[row] = first_step_st;
            first_step_mask[row] = enabled ? 1.0 : 0.0;
            if (enabled) {
                // R90(a)=(-ay,ax), coefficient=(-st*a +/- ct*R90(a))/|a|^2.
                const double cx = (-first_step_st * ax - sign * first_step_ct * ay) / speed_squared;
                const double cy = (-first_step_st * ay + sign * first_step_ct * ax) / speed_squared;
                first_step_D[row + first_step_rows * 0] = cx;
                first_step_D[row + first_step_rows * 1] = cy;
                first_step_D[row + first_step_rows * 2] = -wy * cx + wx * cy;
            }
        }
    }
    d_ocp_qcqp_set_C(0, first_step_C, &problem_);
    d_ocp_qcqp_set_D(0, first_step_D, &problem_);
    d_ocp_qcqp_set_lg(0, first_step_lower, &problem_);
    d_ocp_qcqp_set_ug(0, first_step_upper, &problem_);
    d_ocp_qcqp_set_lg_mask(0, first_step_lower_mask, &problem_);
    d_ocp_qcqp_set_ug_mask(0, first_step_mask, &problem_);

    double initial_state[NX]{};
    std::copy_n(current_body_velocity, 3, initial_state + kVelocityOffset);
    if constexpr (NX == 6) {
        // P6 propagates pose error using the measured yaw for this MPC step.
        for (int j = 0; j < 3; ++j)
            initial_state[j] = current_pose_world[j] - reference[0][j];

        double A[6 * 6]{};
        for (int j = 0; j < 6; ++j) A[j + 6 * j] = 1.;
        const double c = std::cos(current_pose_world[2]) * control_period_s_;
        const double s = std::sin(current_pose_world[2]) * control_period_s_;
        A[0 + 6 * 3] = c;
        A[0 + 6 * 4] = -s;
        A[1 + 6 * 3] = s;
        A[1 + 6 * 4] = c;
        A[2 + 6 * 5] = control_period_s_;
        for (int stage = 0; stage < K; ++stage) {
            double bias[6]{};
            for (int j = 0; j < 3; ++j)
                bias[j] = reference[stage][j] - reference[stage + 1][j];
            d_ocp_qcqp_set_A(stage, A, &problem_);
            d_ocp_qcqp_set_b(stage, bias, &problem_);
        }
    } else {
        // V3 has fixed dynamics. Its reference enters the linear cost term.
        for (int stage = 1; stage <= K; ++stage) {
            double gradient[3]{};
            for (int i = 0; i < 3; ++i)
                for (int j = 0; j < 3; ++j)
                    gradient[i] -= 2. * state_cost_[i][j] * reference[stage][j];
            d_ocp_qcqp_set_q(stage, gradient, &problem_);
        }
    }
    d_ocp_qcqp_set_lbx(0, initial_state, &problem_);
    d_ocp_qcqp_set_ubx(0, initial_state, &problem_);
}

template<int K, int N, int NX>
int HpipmBackend<K, N, NX>::solveConvexSubproblem(
    const double (&anchor)[K][3],
    double (&u)[K][3])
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
    std::copy_n(cycle_body_velocity_, 3, anchor_velocity);
    // Runtime constraints: rq, qq, uq. Their Hessians are fixed.
    for (int stage = 0; stage <= K; ++stage) {
        std::fill_n(qq_, NX * kMaximumConstraints, 0.);
        std::fill_n(rq_, 3 * kMaximumConstraints, 0.);
        std::fill_n(uq_, kMaximumConstraints, 0.);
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

            std::copy_n(next_anchor_velocity, 3, anchor_velocity);
            d_ocp_qcqp_set_rq(stage, rq_, &problem_);
        }
        d_ocp_qcqp_set_qq(stage, qq_, &problem_);
        d_ocp_qcqp_set_uq(stage, uq_, &problem_);
    }

    // Each convex subproblem starts from a fresh solution and workspace in
    // the existing buffers. HPIPM's create calls clear the backing memory.
    solution_ = d_ocp_qcqp_sol{};
    workspace_ = d_ocp_qcqp_ipm_ws{};
    d_ocp_qcqp_sol_create(&dimension_, &solution_, solution_memory_);
    d_ocp_qcqp_ipm_ws_create(
        &dimension_, &argument_, &workspace_, workspace_memory_);

    d_ocp_qcqp_ipm_solve(&problem_, &solution_, &argument_, &workspace_);
    int status;
    d_ocp_qcqp_ipm_get_status(&workspace_, &status);
    for (int stage = 0; stage < K; ++stage)
        d_ocp_qcqp_sol_get_u(stage, &solution_, u[stage]);
    for (int stage = 0; stage <= K; ++stage)
        d_ocp_qcqp_sol_get_x(stage, &solution_, x_[stage]);
    return status;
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

}  // namespace detail
}  // namespace rss

#endif  // RSS_DETAIL_HPIPM_BACKEND_HPP
