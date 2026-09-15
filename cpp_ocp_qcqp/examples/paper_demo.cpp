#include "rss_mpc/planner.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <string_view>
#include <vector>

namespace {

std::vector<rss_mpc::Pose2D> paperReference(int count) {
    constexpr std::array<std::array<double, 2>, 5> control{{
        {{0.0, 0.0}}, {{0.750, 0.250}}, {{0.250, 0.750}},
        {{1.250, -1.000}}, {{1.000, 0.0}},
    }};
    std::vector<rss_mpc::Pose2D> result(static_cast<std::size_t>(count));
    std::vector<double> cumulative(static_cast<std::size_t>(count), 0.0);
    for (int sample = 0; sample < count; ++sample) {
        const double t = static_cast<double>(sample) / static_cast<double>(count - 1);
        const double one_minus_t = 1.0 - t;
        const double basis[5] = {
            std::pow(one_minus_t, 4),
            4.0 * t * std::pow(one_minus_t, 3),
            6.0 * t * t * one_minus_t * one_minus_t,
            4.0 * t * t * t * one_minus_t,
            std::pow(t, 4),
        };
        for (int i = 0; i < 5; ++i) {
            result[static_cast<std::size_t>(sample)].x += basis[i] * control[i][0];
            result[static_cast<std::size_t>(sample)].y += basis[i] * control[i][1];
        }
        if (sample > 0) {
            const double dx = result[static_cast<std::size_t>(sample)].x -
                              result[static_cast<std::size_t>(sample - 1)].x;
            const double dy = result[static_cast<std::size_t>(sample)].y -
                              result[static_cast<std::size_t>(sample - 1)].y;
            cumulative[static_cast<std::size_t>(sample)] =
                cumulative[static_cast<std::size_t>(sample - 1)] + std::hypot(dx, dy);
        }
    }
    const double length = cumulative.back();
    for (int sample = 0; sample < count; ++sample) {
        const double arc = cumulative[static_cast<std::size_t>(sample)];
        result[static_cast<std::size_t>(sample)].psi =
            2.0 * std::acos(-1.0) * arc * arc / (length * length);
    }
    return result;
}

}  // namespace

int main(int argc, char** argv) {
    const bool dump_predictions = argc == 2 &&
        std::string_view(argv[1]) == "--dump-predictions";
    if (argc != 1 && !dump_predictions) {
        std::cerr << "usage: rss_ocp_qcqp_demo [--dump-predictions]\n";
        return 2;
    }

    const auto config = rss_mpc::PlannerConfig::paperDefaults();
    constexpr int paper_steps = 100;
    const auto full_reference = paperReference(paper_steps);
    rss_mpc::PlannerInput input;
    input.current_pose_world = {0.05, 0.1, 0.2};
    input.current_velocity_body = {0.01, 0.01, 0.01};

    std::cout << std::fixed << std::setprecision(10);

    int completed_steps = 0;
    for (int step = 0; step < paper_steps; ++step) {
        // Python's 1-based step selects path[:, step-1:step+K], clamping
        // lookahead beyond the path end to its last reference pose.
        input.reference_pose_world.clear();
        for (int lookahead = 0; lookahead <= config.horizon; ++lookahead) {
            const int index = std::min(step + lookahead, paper_steps - 1);
            input.reference_pose_world.push_back(full_reference[static_cast<std::size_t>(index)]);
        }

        // Python constructs a fresh HPIPM solver for each MPC call. Do not
        // carry the previous step's warm-start variables into a new problem.
        rss_mpc::RssOcpQcqpPlanner planner(config);
        const auto result = planner.solve(input);
        if (step == 0) {
            std::cout << "first_step_success=" << std::boolalpha << result.diagnostics.success
                      << " message=\"" << result.diagnostics.message << "\"\n";
            for (std::size_t i = 0; i < result.u_sequence.size(); ++i) {
                const auto& u = result.u_sequence[i];
                std::cout << "first_prediction_u[" << i << "] = ["
                          << u.x << ", " << u.y << ", " << u.z << "]\n";
            }
        }
        const int accepted_outer = static_cast<int>(std::count_if(
            result.diagnostics.iterations.begin(), result.diagnostics.iterations.end(),
            [](const rss_mpc::IterationDiagnostics& iteration) { return iteration.accepted; }));
        if (!result.diagnostics.success || accepted_outer == 0 ||
            result.u_sequence.empty() || result.predicted_velocity_body.empty()) {
            std::cerr << "MPC failed at step " << step + 1
                      << ": " << result.diagnostics.message
                      << ", accepted_outer=" << accepted_outer << '\n';
            for (std::size_t outer = 0; outer < result.diagnostics.iterations.size(); ++outer) {
                const auto& d = result.diagnostics.iterations[outer];
                std::cerr << "outer[" << outer << "]: status=" << d.hpipm_status
                          << " accepted=" << d.accepted
                          << " ipm_iter=" << d.hpipm_iterations
                          << " convex_viol=" << d.convex_constraint_violation
                          << " wheel_viol=" << d.wheel_speed_violation
                          << " cone_viol=" << d.steering_cone_violation << '\n';
            }
            break;
        }

        if (dump_predictions) {
            std::cout << std::setprecision(17);
            for (std::size_t horizon_step = 0; horizon_step < result.u_sequence.size(); ++horizon_step) {
                const auto& u = result.u_sequence[horizon_step];
                std::cout << "predicted_u[" << step << "][" << horizon_step << "] = ["
                          << u.x << ", " << u.y << ", " << u.z << "]\n";
            }
            std::cout << std::setprecision(10);
        }

        // Receding horizon: execute only the first control, then use the
        // updated body velocity and Euler-integrated world pose at next step.
        const auto& executed_u = result.u_sequence.front();
        const auto next_velocity = result.predicted_velocity_body.front();
        const double psi = input.current_pose_world.psi;
        const double c = std::cos(psi);
        const double s = std::sin(psi);
        input.current_pose_world.x += config.dt * (c * next_velocity.x - s * next_velocity.y);
        input.current_pose_world.y += config.dt * (s * next_velocity.x + c * next_velocity.y);
        input.current_pose_world.psi += config.dt * next_velocity.z;
        input.current_velocity_body = next_velocity;
        ++completed_steps;
        std::cout << "executed_u[" << step << "] = ["
                  << executed_u.x << ", " << executed_u.y << ", " << executed_u.z
                  << "] accepted_outer=" << accepted_outer << '\n';
    }

    const auto& pose = input.current_pose_world;
    std::cout << "completed_steps=" << completed_steps << '/' << paper_steps
              << " final_pose_world=[" << pose.x << ", " << pose.y << ", " << pose.psi << "]\n";
    return completed_steps == paper_steps ? 0 : 1;
}
