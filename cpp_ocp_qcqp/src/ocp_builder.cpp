#include "ocp_builder.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace rss_mpc::detail {
namespace {

using V2 = std::array<double, 2>;
using V3 = std::array<double, 3>;
using M22 = std::array<std::array<double, 2>, 2>;
using M23 = std::array<std::array<double, 3>, 2>;
using M33 = std::array<std::array<double, 3>, 3>;

V3 toArray(const Vec3& v) { return {v.x, v.y, v.z}; }

M23 wheelMatrix(const WheelPosition& wheel) {
    return {{{1.0, 0.0, -wheel.dy}, {0.0, 1.0, wheel.dx}}};
}

M33 transposeTimes(const M23& h, const M23& b) {
    M33 result{};
    for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 3; ++j) {
            for (int row = 0; row < 2; ++row) {
                result[static_cast<std::size_t>(i)][static_cast<std::size_t>(j)] +=
                    h[static_cast<std::size_t>(row)][static_cast<std::size_t>(i)] *
                    b[static_cast<std::size_t>(row)][static_cast<std::size_t>(j)];
            }
        }
    }
    return result;
}

M23 leftMultiply(const M22& a, const M23& h) {
    M23 result{};
    for (int row = 0; row < 2; ++row) {
        for (int col = 0; col < 3; ++col) {
            for (int k = 0; k < 2; ++k) {
                result[static_cast<std::size_t>(row)][static_cast<std::size_t>(col)] +=
                    a[static_cast<std::size_t>(row)][static_cast<std::size_t>(k)] *
                    h[static_cast<std::size_t>(k)][static_cast<std::size_t>(col)];
            }
        }
    }
    return result;
}

V2 multiply(const M23& a, const V3& x) {
    V2 result{};
    for (int row = 0; row < 2; ++row) {
        for (int col = 0; col < 3; ++col) {
            result[static_cast<std::size_t>(row)] +=
                a[static_cast<std::size_t>(row)][static_cast<std::size_t>(col)] *
                x[static_cast<std::size_t>(col)];
        }
    }
    return result;
}

V3 transposeMultiply(const M23& a, const V2& x) {
    V3 result{};
    for (int col = 0; col < 3; ++col) {
        for (int row = 0; row < 2; ++row) {
            result[static_cast<std::size_t>(col)] +=
                a[static_cast<std::size_t>(row)][static_cast<std::size_t>(col)] *
                x[static_cast<std::size_t>(row)];
        }
    }
    return result;
}

double dot2(const V2& a, const V2& b) { return a[0] * b[0] + a[1] * b[1]; }

double bilinear(const V3& a, const M33& m, const V3& b) {
    double result = 0.0;
    for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 3; ++j) {
            result += a[static_cast<std::size_t>(i)] *
                      m[static_cast<std::size_t>(i)][static_cast<std::size_t>(j)] *
                      b[static_cast<std::size_t>(j)];
        }
    }
    return result;
}

QuadraticConstraint wheelConstraint(const WheelPosition& wheel, double max_speed) {
    QuadraticConstraint c;
    const auto h = wheelMatrix(wheel);
    const auto m = transposeTimes(h, h);
    for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 3; ++j) {
            c.Qq(i + 3, j + 3) = 2.0 * m[static_cast<std::size_t>(i)][static_cast<std::size_t>(j)];
        }
    }
    c.upper = max_speed * max_speed;
    return c;
}

QuadraticConstraint steeringConstraint(const WheelPosition& wheel,
                                       const M22& rotation,
                                       const Vec3& velocity_anchor,
                                       const Vec3& control_anchor) {
    QuadraticConstraint c;
    const auto h = wheelMatrix(wheel);
    const auto m = transposeTimes(h, h);
    const M22 identity_plus_r{{{1.0 + rotation[0][0], rotation[0][1]},
                               {rotation[1][0], 1.0 + rotation[1][1]}}};
    const auto t = leftMultiply(identity_plus_r, h);
    const auto u_mat = leftMultiply(rotation, h);
    const auto tv = multiply(t, toArray(velocity_anchor));
    const auto uu = multiply(u_mat, toArray(control_anchor));
    const V2 ell{{tv[0] + uu[0], tv[1] + uu[1]}};
    const auto t_transpose_ell = transposeMultiply(t, ell);
    const auto u_transpose_ell = transposeMultiply(u_mat, ell);

    for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 3; ++j) {
            const double mij = m[static_cast<std::size_t>(i)][static_cast<std::size_t>(j)];
            c.Qq(i + 3, j + 3) = 2.0 * mij;
            c.Sq(i, j + 3) = mij;
            c.Rq(i, j) = mij;
        }
        c.qq[static_cast<std::size_t>(i + 3)] = -t_transpose_ell[static_cast<std::size_t>(i)];
        c.rq[static_cast<std::size_t>(i)] = -u_transpose_ell[static_cast<std::size_t>(i)];
    }
    c.upper = -0.5 * dot2(ell, ell);
    return c;
}

std::vector<Vec3> anchorVelocities(const Twist2D& initial,
                                   const std::vector<Vec3>& anchor) {
    std::vector<Vec3> velocity(anchor.size() + 1);
    velocity[0] = initial;
    for (std::size_t k = 0; k < anchor.size(); ++k) {
        velocity[k + 1] = {velocity[k].x + anchor[k].x,
                           velocity[k].y + anchor[k].y,
                           velocity[k].z + anchor[k].z};
    }
    return velocity;
}

}  // namespace

OcpProblem buildOcpProblem(const PlannerConfig& config,
                           const PlannerInput& input,
                           const std::vector<Vec3>& anchor) {
    const int horizon = config.horizon;
    if (horizon < 1 || static_cast<int>(anchor.size()) != horizon) {
        throw std::invalid_argument("anchor must contain exactly K control increments");
    }
    if (static_cast<int>(input.reference_pose_world.size()) != horizon + 1) {
        throw std::invalid_argument("reference_pose_world must contain exactly K+1 poses");
    }
    if (config.wheels.empty()) {
        throw std::invalid_argument("at least one wheel is required");
    }
    if (!(config.dt > 0.0) || config.max_steering_rate * config.dt >= 0.5 * std::acos(-1.0)) {
        throw std::invalid_argument("paper assumption requires 0 < max_steering_rate*dt < pi/2");
    }

    OcpProblem problem;
    problem.horizon = horizon;
    problem.dynamics_bias.assign(static_cast<std::size_t>(horizon),
                                 std::vector<double>(kStateDim, 0.0));
    problem.stages.resize(static_cast<std::size_t>(horizon + 1));

    for (int i = 0; i < kStateDim; ++i) {
        problem.A(i, i) = 1.0;
    }
    const double cosine = std::cos(input.current_pose_world.psi);
    const double sine = std::sin(input.current_pose_world.psi);
    problem.A(0, 3) = config.dt * cosine;
    problem.A(0, 4) = -config.dt * sine;
    problem.A(1, 3) = config.dt * sine;
    problem.A(1, 4) = config.dt * cosine;
    problem.A(2, 5) = config.dt;
    for (int i = 0; i < kControlDim; ++i) {
        problem.B(i + 3, i) = 1.0;
    }

    for (int k = 0; k < horizon; ++k) {
        const auto& current_ref = input.reference_pose_world[static_cast<std::size_t>(k)];
        const auto& next_ref = input.reference_pose_world[static_cast<std::size_t>(k + 1)];
        auto& bias = problem.dynamics_bias[static_cast<std::size_t>(k)];
        bias[0] = current_ref.x - next_ref.x;
        bias[1] = current_ref.y - next_ref.y;
        bias[2] = current_ref.psi - next_ref.psi;
    }

    const auto& reference0 = input.reference_pose_world.front();
    problem.initial_state = {
        input.current_pose_world.x - reference0.x,
        input.current_pose_world.y - reference0.y,
        input.current_pose_world.psi - reference0.psi,
        input.current_velocity_body.x,
        input.current_velocity_body.y,
        input.current_velocity_body.z,
    };

    for (int stage = 1; stage <= horizon; ++stage) {
        auto& q = problem.stages[static_cast<std::size_t>(stage)].Q;
        q(0, 0) = 2.0 * config.position_weight;
        q(1, 1) = 2.0 * config.position_weight;
        q(2, 2) = 2.0 * config.heading_weight;
    }
    for (int stage = 0; stage < horizon; ++stage) {
        auto& stage_model = problem.stages[static_cast<std::size_t>(stage)];
        for (int i = 0; i < kControlDim; ++i) {
            stage_model.R(i, i) = 2.0 * (config.control_weight + config.rho);
        }
        const auto& a = anchor[static_cast<std::size_t>(stage)];
        stage_model.r = {-2.0 * config.rho * a.x,
                         -2.0 * config.rho * a.y,
                         -2.0 * config.rho * a.z};
        problem.objective_constant += config.rho * (a.x * a.x + a.y * a.y + a.z * a.z);
    }

    const double delta = config.max_steering_rate * config.dt;
    const M22 rotation1{{{std::sin(delta), -std::cos(delta)},
                         {std::cos(delta), std::sin(delta)}}};
    const M22 rotation2{{{std::sin(delta), std::cos(delta)},
                         {-std::cos(delta), std::sin(delta)}}};
    const auto velocity_anchor = anchorVelocities(input.current_velocity_body, anchor);

    // stage 0: steering constraints for k=1
    for (const auto& wheel : config.wheels) {
        problem.stages[0].constraints.push_back(
            steeringConstraint(wheel, rotation1, velocity_anchor[0], anchor[0]));
        problem.stages[0].constraints.push_back(
            steeringConstraint(wheel, rotation2, velocity_anchor[0], anchor[0]));
    }

    // stages 1..K-1: wheel speed at k=s and steering for k=s+1
    for (int stage = 1; stage < horizon; ++stage) {
        auto& constraints = problem.stages[static_cast<std::size_t>(stage)].constraints;
        for (const auto& wheel : config.wheels) {
            constraints.push_back(wheelConstraint(wheel, config.max_wheel_speed));
        }
        for (const auto& wheel : config.wheels) {
            constraints.push_back(steeringConstraint(
                wheel, rotation1, velocity_anchor[static_cast<std::size_t>(stage)],
                anchor[static_cast<std::size_t>(stage)]));
            constraints.push_back(steeringConstraint(
                wheel, rotation2, velocity_anchor[static_cast<std::size_t>(stage)],
                anchor[static_cast<std::size_t>(stage)]));
        }
    }

    // terminal stage K: wheel speed at k=K
    for (const auto& wheel : config.wheels) {
        problem.stages.back().constraints.push_back(
            wheelConstraint(wheel, config.max_wheel_speed));
    }
    return problem;
}

std::vector<Vec3> predictVelocitiesAsVec3(const Twist2D& initial,
                                          const std::vector<Vec3>& u) {
    std::vector<Vec3> result;
    result.reserve(u.size());
    Vec3 current = initial;
    for (const auto& increment : u) {
        current = {current.x + increment.x,
                   current.y + increment.y,
                   current.z + increment.z};
        result.push_back(current);
    }
    return result;
}

std::pair<double, double> originalConstraintViolation(
    const PlannerConfig& config,
    const Twist2D& initial_velocity,
    const std::vector<Vec3>& u) {
    const double delta = config.max_steering_rate * config.dt;
    const M22 rotations[2] = {
        {{{std::sin(delta), -std::cos(delta)}, {std::cos(delta), std::sin(delta)}}},
        {{{std::sin(delta), std::cos(delta)}, {-std::cos(delta), std::sin(delta)}}},
    };
    const auto predicted = predictVelocitiesAsVec3(initial_velocity, u);
    double wheel_violation = 0.0;
    double cone_violation = 0.0;
    Vec3 previous = initial_velocity;
    for (const auto& current : predicted) {
        for (const auto& wheel : config.wheels) {
            const auto h = wheelMatrix(wheel);
            const auto current_wheel = multiply(h, toArray(current));
            wheel_violation = std::max(
                wheel_violation, std::sqrt(dot2(current_wheel, current_wheel)) - config.max_wheel_speed);
            for (const auto& rotation : rotations) {
                const auto rotated_h = leftMultiply(rotation, h);
                const auto m = transposeTimes(h, rotated_h);
                cone_violation = std::max(cone_violation,
                                          -bilinear(toArray(previous), m, toArray(current)));
            }
        }
        previous = current;
    }
    return {wheel_violation, cone_violation};
}

std::vector<Vec2> firstWheelVelocities(const PlannerConfig& config,
                                       const Twist2D& velocity) {
    std::vector<Vec2> result;
    result.reserve(config.wheels.size());
    for (const auto& wheel : config.wheels) {
        const auto value = multiply(wheelMatrix(wheel), toArray(velocity));
        result.push_back({value[0], value[1]});
    }
    return result;
}

}  // namespace rss_mpc::detail

