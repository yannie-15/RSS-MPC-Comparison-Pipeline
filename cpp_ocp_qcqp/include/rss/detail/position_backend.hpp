#pragma once

namespace rss {
template<int N>
struct RobotConfig;
}

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <memory>

extern "C" {
#include <hpipm_common.h>
#include <hpipm_s_ocp_qcqp.h>
#include <hpipm_s_ocp_qcqp_dim.h>
#include <hpipm_s_ocp_qcqp_ipm.h>
#include <hpipm_s_ocp_qcqp_sol.h>
}

namespace rss::detail {

// P6 state = [ex, ey, e_yaw, vx, vy, omega].
template<int K, int N>
class PositionBackend {
    static constexpr int kMaximumConstraints = 3 * N;

public:
    explicit PositionBackend(const RobotConfig<N>& config) : config_(config)
    {
        dim_mem_.reset(new std::uint8_t[s_ocp_qcqp_dim_memsize(K)]);
        s_ocp_qcqp_dim_create(K, &dim_, dim_mem_.get());
        for (int stage = 0; stage <= K; ++stage) {
            const int nq = stage == 0 ? 2 * N : (stage == K ? N : kMaximumConstraints);
            // x0 is known exactly. Substitute it into b0 and the first
            // steering constraints instead of solving for two coincident bounds.
            s_ocp_qcqp_dim_set_nx(stage, stage == 0 ? 0 : 6, &dim_);
            s_ocp_qcqp_dim_set_nu(stage, stage < K ? 3 : 0, &dim_);
            s_ocp_qcqp_dim_set_nbx(stage, 0, &dim_);
            s_ocp_qcqp_dim_set_nbu(stage, 0, &dim_);
            s_ocp_qcqp_dim_set_ng(stage, stage == 0 ? 2 * N : 0, &dim_);
            s_ocp_qcqp_dim_set_nq(stage, nq, &dim_);
            s_ocp_qcqp_dim_set_ns(stage, 0, &dim_);
            s_ocp_qcqp_dim_set_nbxe(stage, 0, &dim_);
            s_ocp_qcqp_dim_set_nbue(stage, 0, &dim_);
            s_ocp_qcqp_dim_set_nge(stage, 0, &dim_);
            s_ocp_qcqp_dim_set_nqe(stage, 0, &dim_);
        }

        problem_mem_.reset(new std::uint8_t[s_ocp_qcqp_memsize(&dim_)]);
        s_ocp_qcqp_create(&dim_, &qp_, problem_mem_.get());
        s_ocp_qcqp_set_all_zero(&qp_);

        arg_mem_.reset(new std::uint8_t[s_ocp_qcqp_ipm_arg_memsize(&dim_)]);
        s_ocp_qcqp_ipm_arg_create(&dim_, &arg_, arg_mem_.get());
        s_ocp_qcqp_ipm_arg_set_default(SPEED_ABS, &arg_);
        sol_mem_.reset(new std::uint8_t[s_ocp_qcqp_sol_memsize(&dim_)]);
        ws_mem_.reset(new std::uint8_t[s_ocp_qcqp_ipm_ws_memsize(&dim_, &arg_)]);

        float B[6 * 3]{};
        for (int j = 0; j < 3; ++j) B[(3 + j) + 6 * j] = 1.F;
        for (int k = 0; k < K; ++k) s_ocp_qcqp_set_B(k, B, &qp_);

        // HPIPM uses 1/2 x'Qx + q'x + 1/2 u'Ru + r'u.
        float Q[6 * 6]{}, R[3 * 3]{};
        for (int row = 0; row < 3; ++row) {
            for (int col = 0; col < 3; ++col) {
                Q[row + 6 * col] = 2.F * config.Q[row][col];
                R[row + 3 * col] = 2.F * (config.R[row][col] +
                    (row == col ? config.proximal_weight : 0.F));
            }
        }
        for (int k = 1; k <= K; ++k) s_ocp_qcqp_set_Q(k, Q, &qp_);
        for (int k = 0; k < K; ++k) s_ocp_qcqp_set_R(k, R, &qp_);
        setWheelHessians();
    }

    // HPIPM stores pointers to the members of this object.
    PositionBackend(const PositionBackend&) = delete;
    PositionBackend& operator=(const PositionBackend&) = delete;

    void prepareMpcStep(const float (&current_pose_world)[3],
                        const float (&reference)[K + 1][3])
    {
        for (int j = 0; j < 3; ++j) {
            bias_[0][j] = current_pose_world[j] - reference[1][j];
            for (int k = 1; k < K; ++k)
                bias_[k][j] = reference[k][j] - reference[k + 1][j];
        }

        // Freeze the measured heading throughout this prediction window.
        const float c = std::cos(current_pose_world[2]) * config_.control_period_s;
        const float s = std::sin(current_pose_world[2]) * config_.control_period_s;
        rotation_dt_[0][0] = c;
        rotation_dt_[0][1] = -s;
        rotation_dt_[1][0] = s;
        rotation_dt_[1][1] = c;
        rotation_dt_[2][2] = config_.control_period_s;
        float A[6 * 6]{};
        for (int i = 0; i < 6; ++i) A[i + 6 * i] = 1.F;
        for (int i = 0; i < 3; ++i)
            for (int j = 0; j < 3; ++j)
                A[i + 6 * (3 + j)] = rotation_dt_[i][j];
        for (int k = 1; k < K; ++k) s_ocp_qcqp_set_A(k, A, &qp_);
    }

    void solveRss(const float (&velocity)[3], float (&u)[K][3])
    {
        for (auto& increment : u) std::fill_n(increment, 3, 0.F);
        for (int round = 0; round < 2; ++round)
            solveConvexSubproblem(velocity, u);
    }

    // HPIPM solves for differences from the RSS anchor.
    void solveConvexSubproblem(const float (&current_body_velocity)[3], float (&u)[K][3])
    {
        std::copy_n(current_body_velocity, 3, anchor_[0]);
        for (int k = 0; k < K; ++k) {
            // (u_hat + du)' R (u_hat + du) + rho * du' du.
            float r[3]{};
            for (int i = 0; i < 3; ++i) {
                anchor_[k + 1][i] = anchor_[k][i] + u[k][i];
                for (int j = 0; j < 3; ++j)
                    r[i] += 2.F * config_.R[i][j] * u[k][j];
            }
            s_ocp_qcqp_set_r(k, r, &qp_);

            // e[k+1] includes dt R (anchor[k] + dv[k]). dv[0] is zero.
            float b[6]{};
            for (int i = 0; i < 3; ++i) {
                b[i] = bias_[k][i];
                for (int j = 0; j < 3; ++j)
                    b[i] += rotation_dt_[i][j] * anchor_[k][j];
            }
            s_ocp_qcqp_set_b(k, b, &qp_);
        }
        updateWheelConstraints();
        solve();
        for (int k = 0; k < K; ++k) {
            float du[3];
            s_ocp_qcqp_sol_get_u(k, &solution_, du);
            for (int j = 0; j < 3; ++j)
                u[k][j] += du[j];
        }
    }

    s_ocp_qcqp qp_{};
    s_ocp_qcqp_sol solution_{};
    s_ocp_qcqp_ipm_ws workspace_{};
    float anchor_[K + 1][3]{};

private:
    static float speedScaleSquared(float limit)
    {
        // A zero-speed bound stays unscaled.
        const float square = limit * limit;
        return square > 0.F ? square : 1.F;
    }

    // The last three state entries are the body velocity. HPIPM stores matrices
    // column by column, including when several constraints share one buffer.
    void setWheelHessians()
    {
        const float scale = speedScaleSquared(config_.max_wheel_speed_mps);
        // Fixed quadratic-constraint Hessians Rq, Sq and Qq. Their linear terms
        // rq, qq and bounds uq are refreshed for every convex subproblem.
        constexpr std::size_t Rq_size = 9U * kMaximumConstraints;
        constexpr std::size_t Sq_size = 3U * 6 * kMaximumConstraints;
        constexpr std::size_t Qq_size = 6 * 6 * kMaximumConstraints;
        constexpr std::size_t hessian_size = Rq_size + Sq_size + Qq_size;
        std::unique_ptr<float[]> buffer(new float[hessian_size]);
        float* Rq = buffer.get();
        float* Sq = Rq + Rq_size;
        float* Qq = Sq + Sq_size;

        for (int stage = 0; stage <= K; ++stage) {
            std::fill_n(Rq, Rq_size, 0.0F);
            std::fill_n(Sq, Sq_size, 0.0F);
            std::fill_n(Qq, Qq_size, 0.0F);
            // Speed rows come first, then two steering rows per wheel.
            const int speed_rows = stage > 0 ? N : 0;
            for (int wheel = 0; wheel < N; ++wheel) {
                const float x = config_.wheel_positions_m[wheel][0];
                const float y = config_.wheel_positions_m[wheel][1];
                const float wheel_quadratic[3][3]{
                    {1.0F, 0.0F, -y},
                    {0.0F, 1.0F, x},
                    {-y, x, x * x + y * y},
                };
                for (int column = 0; column < 3; ++column) {
                    for (int row = 0; row < 3; ++row) {
                        const float value = wheel_quadratic[row][column];
                        const int state_row = row + 3;
                        const int state_column = column + 3;
                        if (stage > 0)
                            Qq[state_row + 6 * (wheel * 6 + state_column)] = 2.F * value / scale;
                        if (stage == K) continue;
                        for (int side = 0; side < 2; ++side) {
                            const int constraint = speed_rows + 2 * wheel + side;
                            const int packed_column = constraint * 6 + state_column;
                            Rq[row + 3 * (constraint * 3 + column)] = value;
                            Sq[row + 3 * packed_column] = value;
                            Qq[state_row + 6 * packed_column] = 2.0F * value;
                        }
                    }
                }
            }

            if (stage < K) {
                s_ocp_qcqp_set_Rq(stage, Rq, &qp_);
                if (stage > 0) s_ocp_qcqp_set_Sq(stage, Sq, &qp_);
            }
            if (stage > 0) s_ocp_qcqp_set_Qq(stage, Qq, &qp_);
        }
    }

    // For one wheel, a and b are its anchor velocities at k and k+1.
    // In deviations from the anchor the steering row has constant -a' R b,
    // velocity gradient -H'(R b + R' a) and increment gradient -H' R' a.
    void updateWheelConstraints()
    {
        const float limit = config_.max_wheel_speed_mps;
        const float scale = speedScaleSquared(limit);
        const float angle = config_.max_wheel_steering_rate_rad_per_s * config_.control_period_s;
        const float sn = std::sin(angle), cs = std::cos(angle);
        float D[2 * N * 3]{}, upper[2 * N]{}, mask[2 * N]{}, disabled[2 * N]{};
        float rq[3 * kMaximumConstraints], uq[kMaximumConstraints];

        for (int k = 0; k <= K; ++k) {
            std::fill_n(qq_, 6 * kMaximumConstraints, 0.F);
            std::fill_n(rq, 3 * kMaximumConstraints, 0.F);
            std::fill_n(uq, kMaximumConstraints, 0.F);
            for (int i = 0; i < N; ++i) {
                const float x = config_.wheel_positions_m[i][0];
                const float y = config_.wheel_positions_m[i][1];
                const float ax = anchor_[k][0] - y * anchor_[k][2];
                const float ay = anchor_[k][1] + x * anchor_[k][2];
                const float speed2 = ax * ax + ay * ay;
                if (k > 0) {
                    // ||a + H dv||^2 <= limit^2, scaled on both sides.
                    float* q = qq_ + 6 * i + 3;
                    q[0] = 2.F * ax / scale;
                    q[1] = 2.F * ay / scale;
                    q[2] = 2.F * (-y * ax + x * ay) / scale;
                    uq[i] = (limit * limit - speed2) / scale;
                }
                if (k == K) continue;

                const float bx = anchor_[k + 1][0] - y * anchor_[k + 1][2];
                const float by = anchor_[k + 1][1] + x * anchor_[k + 1][2];
                for (int side = 0; side < 2; ++side) {
                    const float c = side == 0 ? cs : -cs;
                    const int row = (k == 0 ? 0 : N) + 2 * i + side;
                    const float rax = sn * ax + c * ay, ray = sn * ay - c * ax;
                    const float rbx = sn * bx - c * by, rby = sn * by + c * bx;
                    rq[3 * row] = -rax;
                    rq[3 * row + 1] = -ray;
                    rq[3 * row + 2] = y * rax - x * ray;
                    uq[row] = ax * rbx + ay * rby;

                    if (k > 0) {
                        float* q = qq_ + 6 * row + 3;
                        q[0] = -(rax + rbx);
                        q[1] = -(ray + rby);
                        q[2] = y * (rax + rbx) - x * (ray + rby);
                    } else if (std::hypot(ax, ay) > 1.0e-12F) {
                        // The exact first cone is linear because dv[0] = 0.
                        const float dx = -rax / speed2, dy = -ray / speed2;
                        D[row] = dx;
                        D[row + 2 * N] = dy;
                        D[row + 4 * N] = -y * dx + x * dy;
                        upper[row] = (sn * (ax * bx + ay * by) - c * (ax * by - ay * bx)) / speed2;
                        mask[row] = 1.F;
                    }
                }
            }
            if (k == 0) {
                s_ocp_qcqp_set_D(0, D, &qp_);
                s_ocp_qcqp_set_lg(0, disabled, &qp_);
                s_ocp_qcqp_set_ug(0, upper, &qp_);
                s_ocp_qcqp_set_lg_mask(0, disabled, &qp_);
                s_ocp_qcqp_set_ug_mask(0, mask, &qp_);
            } else {
                s_ocp_qcqp_set_qq(k, qq_, &qp_);
            }
            if (k < K) s_ocp_qcqp_set_rq(k, rq, &qp_);
            s_ocp_qcqp_set_uq(k, uq, &qp_);
        }
    }

    void solve()
    {
        solution_ = {};
        workspace_ = {};
        s_ocp_qcqp_sol_create(&dim_, &solution_, sol_mem_.get());
        s_ocp_qcqp_ipm_ws_create(&dim_, &arg_, &workspace_, ws_mem_.get());
        s_ocp_qcqp_ipm_solve(&qp_, &solution_, &arg_, &workspace_);
    }

    const RobotConfig<N>& config_;
    float rotation_dt_[3][3]{};
    float bias_[K][3]{};
    float qq_[6 * kMaximumConstraints]{};
    s_ocp_qcqp_dim dim_{};
    s_ocp_qcqp_ipm_arg arg_{};
    std::unique_ptr<std::uint8_t[]> dim_mem_, problem_mem_, arg_mem_, sol_mem_, ws_mem_;
};

}  // namespace rss::detail
