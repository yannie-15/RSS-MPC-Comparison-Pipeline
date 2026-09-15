#include "rss_mpc/planner.hpp"

#include "hpipm_solver.hpp"
#include "ocp_builder.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <utility>

namespace rss_mpc {

PlannerConfig PlannerConfig::paperDefaults() {
    PlannerConfig config;
    const double half_length = 0.655 / 2.0;
    const double half_width = 0.335 / 2.0;
    config.wheels = {
        {half_length, half_width},
        {-half_length, half_width},
        {-half_length, -half_width},
        {half_length, -half_width},
    };
    return config;
}

struct RssOcpQcqpPlanner::Impl {
    explicit Impl(PlannerConfig cfg)
        : config(std::move(cfg)) {
        if (config.horizon < 1 || config.outer_iterations < 1) {
            throw std::invalid_argument("horizon and outer_iterations must be positive");
        }
        if (config.wheels.empty()) {
            throw std::invalid_argument("paper model requires at least one wheel");
        }
        if (!(config.dt > 0.0) || !(config.max_wheel_speed > 0.0) ||
            !(config.max_steering_rate > 0.0) || !(config.control_weight > 0.0) ||
            config.rho < 0.0 || config.hpipm_max_iterations < 1 ||
            !(config.hpipm_tolerance > 0.0) || !(config.feasibility_tolerance > 0.0)) {
            throw std::invalid_argument("planner configuration contains invalid limits or weights");
        }
        solver = std::make_unique<detail::HpipmOcpQcqpSolver>(config);
    }

    PlannerConfig config;
    std::unique_ptr<detail::HpipmOcpQcqpSolver> solver;
};

RssOcpQcqpPlanner::RssOcpQcqpPlanner(PlannerConfig config)
    : impl_(std::make_unique<Impl>(std::move(config))) {}

RssOcpQcqpPlanner::~RssOcpQcqpPlanner() = default;
RssOcpQcqpPlanner::RssOcpQcqpPlanner(RssOcpQcqpPlanner&&) noexcept = default;
RssOcpQcqpPlanner& RssOcpQcqpPlanner::operator=(RssOcpQcqpPlanner&&) noexcept = default;

const PlannerConfig& RssOcpQcqpPlanner::config() const noexcept { return impl_->config; }

PlannerOutput RssOcpQcqpPlanner::solve(const PlannerInput& input) {
    if (static_cast<int>(input.reference_pose_world.size()) != impl_->config.horizon + 1) {
        throw std::invalid_argument("reference_pose_world size must equal horizon+1");
    }
    const auto finite_pose = [](const Pose2D& pose) {
        return std::isfinite(pose.x) && std::isfinite(pose.y) && std::isfinite(pose.psi);
    };
    const bool finite_velocity = std::isfinite(input.current_velocity_body.x) &&
                                 std::isfinite(input.current_velocity_body.y) &&
                                 std::isfinite(input.current_velocity_body.z);
    if (!finite_pose(input.current_pose_world) || !finite_velocity ||
        !std::all_of(input.reference_pose_world.begin(), input.reference_pose_world.end(),
                     finite_pose)) {
        throw std::invalid_argument("planner input must contain finite values");
    }

    std::vector<Vec3> incumbent(static_cast<std::size_t>(impl_->config.horizon));
    const auto initial_violation = detail::originalConstraintViolation(
        impl_->config, input.current_velocity_body, incumbent);
    bool has_incumbent = initial_violation.first <= impl_->config.feasibility_tolerance &&
                         initial_violation.second <= impl_->config.feasibility_tolerance;

    PlannerOutput output;
    output.diagnostics.initial_anchor_feasible = has_incumbent;
    output.diagnostics.iterations.reserve(static_cast<std::size_t>(impl_->config.outer_iterations));

    for (int outer = 0; outer < impl_->config.outer_iterations; ++outer) {
        const auto problem = detail::buildOcpProblem(impl_->config, input, incumbent);
        const auto solution = impl_->solver->solve(problem);
        IterationDiagnostics diagnostics;
        diagnostics.hpipm_status = solution.status;
        diagnostics.hpipm_iterations = solution.iterations;
        diagnostics.solve_time_ms = solution.solve_time_ms;
        diagnostics.residual_stationarity = solution.residual_stationarity;
        diagnostics.residual_equality = solution.residual_equality;
        diagnostics.residual_inequality = solution.residual_inequality;
        diagnostics.residual_complementarity = solution.residual_complementarity;
        diagnostics.convex_constraint_violation =
            detail::maximumConvexConstraintViolation(problem, solution);
        const auto original_violation = detail::originalConstraintViolation(
            impl_->config, input.current_velocity_body, solution.controls);
        diagnostics.wheel_speed_violation = original_violation.first;
        diagnostics.steering_cone_violation = original_violation.second;

        const bool finite = std::all_of(solution.controls.begin(), solution.controls.end(),
                                        [](const Vec3& value) {
                                            return std::isfinite(value.x) && std::isfinite(value.y) &&
                                                   std::isfinite(value.z);
                                        });
        diagnostics.accepted = solution.status == 0 && finite &&
            diagnostics.convex_constraint_violation <= impl_->config.feasibility_tolerance &&
            diagnostics.wheel_speed_violation <= impl_->config.feasibility_tolerance &&
            diagnostics.steering_cone_violation <= impl_->config.feasibility_tolerance;
        if (diagnostics.accepted) {
            incumbent = solution.controls;
            has_incumbent = true;
        }
        output.diagnostics.iterations.push_back(diagnostics);
    }

    output.u_sequence = incumbent;
    output.predicted_velocity_body = detail::predictVelocitiesAsVec3(
        input.current_velocity_body, incumbent);
    if (!output.predicted_velocity_body.empty()) {
        output.first_wheel_velocity_body = detail::firstWheelVelocities(
            impl_->config, output.predicted_velocity_body.front());
    }
    output.diagnostics.success = has_incumbent;
    output.diagnostics.message = has_incumbent
        ? "feasible incumbent returned"
        : "no feasible incumbent available";
    return output;
}

}  // namespace rss_mpc
